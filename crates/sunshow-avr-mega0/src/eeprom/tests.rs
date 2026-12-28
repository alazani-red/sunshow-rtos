use super::*;
use core::task::Poll::{Pending, Ready};

// 1 バイトだけロードできる模擬ページバッファ。Busy 中の読み出しは試験を失敗させる。
pub(super) struct Registers {
    bytes: [u8; CAPACITY],
    status: u8,
    buffer: Option<(u8, u8)>,
    clears: usize,
    starts: usize,
    fail_clear: bool,
    fail_load: bool,
}

impl Registers {
    pub(super) unsafe fn new() -> Self {
        Self {
            bytes: [0xff; CAPACITY],
            status: 0,
            buffer: None,
            clears: 0,
            starts: 0,
            fail_clear: false,
            fail_load: false,
        }
    }

    pub(super) fn status(&self) -> u8 {
        self.status
    }

    pub(super) fn read(&self, address: u8) -> u8 {
        assert_eq!(self.status & 3, 0);
        self.bytes[address as usize]
    }

    pub(super) fn clear_buffer(&mut self) -> Result<(), Error> {
        assert_eq!(self.status & 3, 0);
        self.buffer = None;
        self.clears += 1;
        self.status = if self.fail_clear { 4 } else { 0 };
        Ok(())
    }

    pub(super) fn load(&mut self, address: u8, value: u8) {
        assert!(self.buffer.is_none());
        assert_eq!(self.status, 0);
        self.buffer = Some((address, value));
        if self.fail_load {
            self.status = 4;
        }
    }

    pub(super) fn erase_write(&mut self) -> Result<(), Error> {
        assert!(self.buffer.is_some());
        assert_eq!(self.status, 0);
        self.starts += 1;
        self.status = 2;
        Ok(())
    }

    fn complete(&mut self) {
        assert_eq!(self.status, 2);
        let (address, value) = self.buffer.take().unwrap();
        self.bytes[address as usize] = value;
        self.status = 0;
    }
}

fn device() -> Mega0Eeprom {
    // SAFETY: テスト専用の独立した模擬 EEPROM を生成する。
    unsafe { Mega0Eeprom::new() }
}

#[test]
fn boundaries_checked_before_any_side_effect() {
    let mut d = device();
    let mut dest = [11, 22];
    for address in [255, 256, usize::MAX] {
        assert_eq!(d.read(address, &mut dest), Err(Error::OutOfRange));
        assert_eq!(dest, [11, 22]);
        assert!(matches!(
            d.write(address, &[1, 2], 8),
            Err(Error::OutOfRange)
        ));
    }
    assert_eq!(d.read_byte(256), Err(Error::OutOfRange));
    assert_eq!(
        d.start_write_byte(usize::MAX, 0, 0, 8),
        Err(Error::OutOfRange)
    );
    assert_eq!(d.read(256, &mut []), Ok(()));
    assert_eq!(d.read(257, &mut []), Err(Error::OutOfRange));
    assert_eq!(d.write(256, &[], 8).unwrap().poll(1), Ok(Ready(())));
    for t in [0, 32768, u16::MAX] {
        assert_eq!(d.start_write_byte(255, 1, 0, t), Err(Error::InvalidTimeout));
        assert!(matches!(d.write(0, &[1], t), Err(Error::InvalidTimeout)));
    }
    assert_eq!(d.io.clears, 0);
    assert_eq!(d.io.starts, 0);
}

#[test]
fn both_busy_flags_block_memory_access_and_writes() {
    let mut d = device();
    for status in [1, 2, 3] {
        d.io.status = status;
        assert!(d.is_busy());
        assert!(sunshow_hal::ByteEeprom::is_busy(&d));
        assert_eq!(d.read_byte(0), Err(Error::Busy));
        assert_eq!(d.read(0, &mut [0; 2]), Err(Error::Busy));
        assert_eq!(d.start_write_byte(10, 42, 0, 8), Err(Error::Busy));
        assert!(matches!(d.write(0, &[1], 8), Err(Error::Busy)));
    }
    assert_eq!(d.io.clears, 0);
}

#[test]
fn one_byte_clear_stale_buffer_skip_unchanged_and_verify_once() {
    let mut d = device();
    d.io.buffer = Some((3, 0));
    assert_eq!(d.start_write_byte(255, 0xff, 0, 8), Ok(Ready(())));
    assert_eq!(d.io.clears, 0);
    assert_eq!(d.poll_write(0), Err(Error::NoWrite));
    assert_eq!(d.start_write_byte(255, 0x12, 0, 8), Ok(Pending));
    assert_eq!(d.io.buffer, Some((255, 0x12)));
    assert_eq!(d.poll_write(2), Ok(Pending));
    assert_eq!(d.read_byte(0), Err(Error::Busy));
    d.io.complete();
    assert!(!d.is_busy());
    assert_eq!(d.start_write_byte(3, 0, 5, 8), Err(Error::Busy));
    assert_eq!(d.read_byte(255), Err(Error::Busy));
    assert_eq!(d.poll_write(8), Ok(Ready(())));
    assert_eq!(d.poll_write(9), Err(Error::NoWrite));
    assert_eq!(d.read_byte(255), Ok(0x12));
    assert_eq!(d.read_byte(3), Ok(0xff));
    assert_eq!(d.io.starts, 1);
}

#[test]
fn buffer_errors_stop_before_erase_write() {
    let mut d = device();
    d.io.fail_clear = true;
    assert_eq!(d.start_write_byte(20, 9, 0, 10), Err(Error::Write));
    d.io.fail_clear = false;
    d.io.fail_load = true;
    assert_eq!(d.start_write_byte(20, 9, 0, 10), Err(Error::Write));
    assert_eq!(d.io.starts, 0);
    assert_eq!(d.poll_write(1), Err(Error::NoWrite));
}

#[test]
fn timeout_across_wrap_cannot_cancel_or_reuse_busy_hardware() {
    let mut d = device();
    assert_eq!(d.start_write_byte(0, 1, 65534, 6), Ok(Pending));
    assert_eq!(d.poll_write(3), Ok(Pending));
    assert_eq!(d.poll_write(4), Err(Error::Timeout));
    assert!(d.is_busy());
    assert!(sunshow_hal::ByteEeprom::is_busy(&d));
    assert_eq!(d.read_byte(0), Err(Error::Busy));
    assert_eq!(d.start_write_byte(1, 2, 5, 6), Err(Error::Busy));
    d.io.complete();
    assert!(!sunshow_hal::ByteEeprom::is_busy(&d));
    assert_eq!(d.poll_write(7), Err(Error::NoWrite));
    assert_eq!(d.read_byte(0), Ok(1));
    assert_eq!(d.io.starts, 1);
}

#[test]
fn whole_array_page_boundaries_and_same_value_skips() {
    let mut d = device();
    let mut bytes = [0xff; CAPACITY];
    for i in [0, 63, 64, 127, 128, 191, 192, 255] {
        bytes[i] = i as u8 ^ 0x55;
    }
    {
        let mut w = d.write(0, &bytes, 9).unwrap();
        for (i, &value) in bytes.iter().enumerate() {
            assert_eq!(w.position(), i);
            if value != 0xff {
                assert_eq!(w.poll(1), Ok(Pending));
                assert_eq!(w.position(), i);
                assert_eq!(w.poll(3), Ok(Pending));
                w.device.io.complete();
            }
            let state = if i == 255 { Ready(()) } else { Pending };
            assert_eq!(w.poll(5), Ok(state));
        }
        assert_eq!(w.position(), 256);
        assert_eq!(w.poll(25), Ok(Ready(())));
    }
    let mut dest = [0; CAPACITY];
    d.read(0, &mut dest).unwrap();
    assert_eq!(dest, bytes);
    assert_eq!((d.io.clears, d.io.starts), (8, 8));
}

#[test]
fn verify_error_write_error_and_timeout_stop_the_sequence() {
    for fault in [Error::Verify, Error::Write, Error::Timeout] {
        let mut d = device();
        let mut w = d.write(62, &[0, 1, 2], 8).unwrap();
        assert_eq!(w.poll(0), Ok(Pending));
        w.device.io.complete();
        assert_eq!(w.poll(4), Ok(Pending));
        assert_eq!(w.poll(5), Ok(Pending));
        if fault != Error::Timeout {
            w.device.io.complete();
            if fault == Error::Write {
                w.device.io.status = 4; // 値が一致しても WRERROR を優先する
            } else {
                w.device.io.bytes[63] ^= 1;
            }
        }
        assert_eq!(w.poll(13), Err(fault));
        assert_eq!(w.poll(20), Err(fault));
        assert_eq!(w.position(), 63);
        assert_eq!(d.io.bytes[62], 0);
        assert_eq!(d.io.bytes[64], 0xff);
        assert_eq!(d.io.starts, 2);
    }
}

#[test]
fn dropping_write_leaves_only_started_byte_for_owner() {
    let mut d = device();
    {
        let mut w = d.write(30, &[3, 5, 7], 12).unwrap();
        assert_eq!(w.poll(1), Ok(Pending));
    }
    assert_eq!(d.poll_write(2), Ok(Pending));
    d.io.complete();
    assert_eq!(d.poll_write(3), Ok(Ready(())));
    assert_eq!(&d.io.bytes[30..33], &[3, 0xff, 0xff]);
}

#[test]
fn reset_during_programming_does_not_resume_or_trust_unverified_bytes() {
    let mut d = device();
    {
        let mut w = d.write(63, &[1, 2, 3], 10).unwrap();
        assert_eq!(w.poll(0), Ok(Pending));
        w.device.io.complete();
        assert_eq!(w.poll(4), Ok(Pending));
        assert_eq!(w.poll(5), Ok(Pending));
    }
    // 実際の中断時の値は不定。先頭だけ完了、第 2 バイトは破損したと仮定する。
    let mut reboot = device();
    reboot.io.bytes = d.io.bytes;
    reboot.io.bytes[64] = 0x91;
    assert_eq!(reboot.poll_write(12), Err(Error::NoWrite));
    assert_eq!(&reboot.io.bytes[63..66], &[1, 0x91, 0xff]);
    assert_eq!(reboot.io.starts, 0);
}

#[test]
fn byte_eeprom_trait_read_write_and_error_mapping() {
    use sunshow_hal::{ByteEeprom, HalError};

    let mut d = device();
    assert_eq!(ByteEeprom::capacity(&d), CAPACITY);
    assert!(!ByteEeprom::is_busy(&d));
    assert_eq!(
        ByteEeprom::start_write_byte(&mut d, CAPACITY, 0x12, 0, 8),
        Err(HalError::InvalidConfig)
    );
    assert_eq!(
        ByteEeprom::start_write_byte(&mut d, 4, 0x5A, 0, 8),
        Ok(Pending)
    );
    assert!(ByteEeprom::is_busy(&d));
    d.io.complete();
    // ハードウェアが完了しても、読戻しを検証するまでは次のバイトに進めない。
    assert!(!d.is_busy());
    assert!(ByteEeprom::is_busy(&d));
    assert_eq!(ByteEeprom::read(&d, 4, &mut [0]), Err(HalError::BusBusy));
    assert_eq!(ByteEeprom::poll_write(&mut d, 2), Ok(Ready(())));
    assert!(!ByteEeprom::is_busy(&d));
    let mut out = [0u8; 1];
    ByteEeprom::read(&d, 4, &mut out).unwrap();
    assert_eq!(out, [0x5A]);
    assert_eq!(
        ByteEeprom::start_write_byte(&mut d, 4, 0x5A, 3, 8),
        Ok(Ready(()))
    );
    assert!(!ByteEeprom::is_busy(&d));
}

#[test]
fn journal_recovers_after_each_byte_and_retries_from_persisted_data() {
    use sunshow_journal::record::{Record, SLOT_BYTES, Value, interrupted, load};
    use sunshow_journal::{EepromJournalStore, Progress, Store, Update};

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Number(u8);
    impl Value for Number {
        const TAG: u8 = b'N';
        fn encode(self) -> u8 {
            self.0
        }
        fn decode(byte: u8) -> Option<Self> {
            Some(Self(byte))
        }
    }

    type Journal = EepromJournalStore<Mega0Eeprom, 2>;
    fn reboot(bytes: [u8; CAPACITY]) -> Journal {
        let mut d = device();
        d.io.bytes = bytes;
        Journal::new(d, 16, 10).unwrap()
    }

    // 0 は準備印、1..SLOT_BYTES は本文、SLOT_BYTES は確定印。
    fn save(store: &mut Journal, value: u8, stop_after: Option<usize>) {
        let mut update = Update::new(store, Number(value)).unwrap();
        for step in 0..=SLOT_BYTES {
            let now = step as u16 * 3;
            if step == SLOT_BYTES {
                assert_eq!(update.advance(store, now), Ok(Progress::Ready));
                update.commit(store, now).unwrap();
            } else {
                assert_eq!(update.advance(store, now), Ok(Progress::Writing));
            }
            if store.is_busy() {
                assert_eq!(store.poll_write(now + 1), Ok(Pending));
                store.eeprom_mut().io.complete();
                assert!(store.is_busy());
                assert!(store.slots().is_none());
            }
            // 同値の確認後、または物理完了直後の読戻し検証前にリセットする。
            if stop_after == Some(step) {
                return;
            }
            if store.is_busy() {
                assert_eq!(store.poll_write(now + 2), Ok(Ready(())));
            }
        }
        assert_eq!(update.advance(store, (SLOT_BYTES as u16 + 1) * 3), Ok(Progress::Verified));
    }

    let mut initial = reboot([0xff; CAPACITY]);
    save(&mut initial, 10, None);
    save(&mut initial, 20, None);
    for step in 0..=SLOT_BYTES {
        let mut store = reboot(initial.eeprom().io.bytes);
        save(&mut store, 30, Some(step));
        let mut resumed = reboot(store.eeprom().io.bytes);
        let slots = resumed.slots().unwrap();
        let committed = step == SLOT_BYTES;
        assert_eq!(interrupted(&slots), !committed);
        let expected = if committed {
            Record {
                index: 0,
                generation: 2,
                value: Number(30),
            }
        } else {
            Record {
                index: 1,
                generation: 1,
                value: Number(20),
            }
        };
        assert_eq!(load(&slots), Ok(Some(expected)));
        save(&mut resumed, 40, None);
        let latest = load::<Number, 2>(&resumed.slots().unwrap()).unwrap().unwrap();
        assert_eq!(latest.generation, expected.generation + 1);
        assert_eq!(latest.value, Number(40));
    }
}
