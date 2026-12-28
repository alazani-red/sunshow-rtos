use super::*;
use record::{Fault, Record, SLOT_BYTES, interrupted, load, prepare};

const EMPTY: Slot = [0xff; SLOT_BYTES];

#[test]
fn record_checksum_matches_fixed_vectors() {
    assert_eq!(record::crc16(b""), 0xffff);
    assert_eq!(record::crc16(b"123456789"), 0x29b1);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Number(u8);

impl Value for Number {
    const TAG: u8 = b'N';

    fn encode(self) -> u8 {
        self.0
    }

    fn decode(byte: u8) -> Option<Self> {
        (byte < 128).then_some(Self(byte))
    }
}

struct Memory<const N: usize> {
    data: [Slot; N],
    changes: [usize; N],
    readable: bool,
    writable: bool,
}

impl<const N: usize> Memory<N> {
    fn new(data: [Slot; N]) -> Self {
        Self {
            data,
            changes: [0; N],
            readable: true,
            writable: true,
        }
    }
}

impl<const N: usize> Store<N> for Memory<N> {
    fn slots(&self) -> Option<[Slot; N]> {
        self.readable.then_some(self.data)
    }

    fn write(&mut self, index: usize, offset: usize, value: u8, _: u16) -> bool {
        if self.writable {
            if offset == COMMIT_OFFSET && self.data[index][offset] != value {
                self.changes[index] += 1;
            }
            self.data[index][offset] = value;
        }
        self.writable
    }
}

fn committed<const N: usize>(generation: u16) -> Slot {
    let previous = Record {
        generation: generation.wrapping_sub(1),
        index: usize::from(generation.wrapping_sub(1)) % N,
        value: Number(0),
    };
    let mut bytes = prepare::<_, N>(Some(previous), Number(1)).bytes;
    bytes[COMMIT_OFFSET] = COMMITTED;
    bytes
}

fn rotate<const N: usize>() {
    // 空の初回と、世代番号が 0xffff から 0 に戻る直前をそれぞれ起点にする。
    let full = core::array::from_fn(|i| committed::<N>((i as u16).wrapping_sub(N as u16)));
    for initial in [[EMPTY; N], full] {
        let mut mem = Memory::new(initial);
        for i in 0..2 * N {
            let previous = load::<Number, N>(&mem.data).unwrap();
            let value = Number(i as u8);
            let mut update = Update::new(&mem, value).unwrap();
            for _ in 0..SLOT_BYTES {
                assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Writing));
                // 各バイト境界の再読出しで未確定の内容を採用しない。
                assert!(interrupted(&mem.data));
                assert_eq!(load(&mem.data), Ok(previous));
            }
            assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Ready));
            update.commit(&mut mem, 0).unwrap();
            assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Verified));
            assert!(!interrupted(&mem.data));
            let current = load::<Number, N>(&mem.data).unwrap().unwrap();
            assert_eq!(current.index, i % N);
            assert_eq!(current.generation, i as u16);
            assert_eq!(current.value, value);
        }
        assert_eq!(mem.changes, [4; N]);
    }
}

#[test]
fn rotation_and_generation_wrap() {
    rotate::<2>();
    rotate::<4>();
    rotate::<8>();
    rotate::<16>();
}

#[test]
fn corrupt_or_incompatible_data_never_falls_back() {
    let mut data = [committed::<4>(0), committed::<4>(1), EMPTY, EMPTY];
    for byte in 0..SLOT_BYTES {
        data[1][byte] ^= 1;
        assert_eq!(load::<Number, 4>(&data), Err(Fault::Corrupt));
        data[1][byte] ^= 1;
    }
    // 先頭の記録だけでも面数の取り違えを検出する。
    assert_eq!(committed::<2>(0)[1], 1);
    for other in [committed::<2>(0), committed::<8>(0), committed::<16>(0)] {
        assert_eq!(
            load::<Number, 4>(&[other, EMPTY, EMPTY, EMPTY]),
            Err(Fault::Corrupt)
        );
    }
    let mut invalid = prepare::<_, 4>(None, Number(128)).bytes;
    invalid[COMMIT_OFFSET] = COMMITTED;
    assert_eq!(
        load::<Number, 4>(&[invalid, EMPTY, EMPTY, EMPTY]),
        Err(Fault::Corrupt)
    );
}

#[test]
fn gaps_wrong_indices_and_misplaced_pending_are_rejected() {
    let first = committed::<4>(0);
    let pending = prepare::<_, 4>(None, Number(0)).bytes;
    for data in [
        [first, EMPTY, committed::<4>(2), EMPTY],
        [first, committed::<4>(5), EMPTY, EMPTY],
        [first, first, EMPTY, EMPTY],
        [committed::<4>(4), EMPTY, EMPTY, EMPTY],
        [first, EMPTY, pending, EMPTY],
        [first, pending, pending, EMPTY],
    ] {
        assert_eq!(load::<Number, 4>(&data), Err(Fault::Conflict));
    }
}

#[test]
fn commit_requires_verification_and_is_single_use() {
    let mut mem = Memory::new([committed::<4>(0), EMPTY, EMPTY, EMPTY]);
    let mut update = Update::new(&mem, Number(2)).unwrap();
    assert_eq!(update.commit(&mut mem, 0), Err(Error::NotReady));
    for _ in 0..SLOT_BYTES {
        assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Writing));
    }
    assert_eq!(update.commit(&mut mem, 0), Err(Error::NotReady));
    assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Ready));
    update.commit(&mut mem, 0).unwrap();
    assert_eq!(update.commit(&mut mem, 0), Err(Error::NotReady));
    // 確定時には書き込んだ面以外も再検査する。
    mem.data[0][4] ^= 1;
    assert_eq!(
        update.advance(&mut mem, 0),
        Err(Error::Invalid(Fault::Corrupt))
    );
}

#[test]
fn read_write_and_verification_errors_are_distinct() {
    let mut mem = Memory::new([EMPTY; 4]);
    mem.readable = false;
    assert!(matches!(Update::new(&mem, Number(3)), Err(Error::Read)));
    mem.readable = true;
    let mut update = Update::new(&mem, Number(3)).unwrap();
    mem.writable = false;
    assert_eq!(update.advance(&mut mem, 0), Err(Error::Write));
    mem.writable = true;
    let mut update = Update::new(&mem, Number(3)).unwrap();
    assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Writing));
    mem.data[0] = EMPTY;
    assert_eq!(update.advance(&mut mem, 0), Err(Error::Verify));
    assert_eq!(mem.data, [EMPTY; 4]);

    let mut update = Update::new(&mem, Number(3)).unwrap();
    for _ in 0..SLOT_BYTES {
        assert_eq!(update.advance(&mut mem, 0), Ok(Progress::Writing));
    }
    mem.data[0][4] ^= 1;
    assert_eq!(update.advance(&mut mem, 0), Err(Error::Verify));
    assert_eq!(update.commit(&mut mem, 0), Err(Error::NotReady));
}

#[test]
fn eeprom_journal_store_bridges_byte_eeprom_trait() {
    use core::task::Poll;
    use sunshow_hal::{ByteEeprom, HalError};

    struct MockEeprom {
        bytes: [u8; 64],
    }
    impl ByteEeprom for MockEeprom {
        fn capacity(&self) -> usize {
            self.bytes.len()
        }
        fn is_busy(&self) -> bool {
            false
        }
        fn read(&self, offset: usize, dest: &mut [u8]) -> Result<(), HalError> {
            let end = offset.checked_add(dest.len()).ok_or(HalError::InvalidConfig)?;
            let src = self.bytes.get(offset..end).ok_or(HalError::InvalidConfig)?;
            dest.copy_from_slice(src);
            Ok(())
        }
        fn start_write_byte(
            &mut self,
            offset: usize,
            value: u8,
            _now_ms: u16,
            timeout_ms: u16,
        ) -> Result<Poll<()>, HalError> {
            if timeout_ms == 0 {
                return Err(HalError::InvalidConfig);
            }
            let slot = self.bytes.get_mut(offset).ok_or(HalError::InvalidConfig)?;
            *slot = value;
            Ok(Poll::Ready(()))
        }
        fn poll_write(&mut self, _now_ms: u16) -> Result<Poll<()>, HalError> {
            Ok(Poll::Ready(()))
        }
    }

    // 容量超過とタイムアウト 0 を拒否
    assert_eq!(
        EepromJournalStore::<MockEeprom, 4>::new(MockEeprom { bytes: [0xff; 64] }, 40, 10).err(),
        Some(HalError::InvalidConfig)
    );
    assert_eq!(
        EepromJournalStore::<MockEeprom, 4>::new(MockEeprom { bytes: [0xff; 64] }, 16, 0).err(),
        Some(HalError::InvalidConfig)
    );

    let mut store =
        EepromJournalStore::<MockEeprom, 4>::new(MockEeprom { bytes: [0xff; 64] }, 16, 10).unwrap();
    let mut update = Update::new(&store, Number(21)).unwrap();
    loop {
        match update.advance(&mut store, 1).unwrap() {
            Progress::Writing => {}
            Progress::Ready => break,
            Progress::Verified => panic!("unexpected Verified before commit"),
        }
    }
    update.commit(&mut store, 2).unwrap();
    assert_eq!(update.advance(&mut store, 3), Ok(Progress::Verified));
    assert_eq!(
        load::<Number, 4>(&store.slots().unwrap())
            .unwrap()
            .unwrap()
            .value,
        Number(21)
    );
    // base_offset より前の領域は未汚染
    assert!(store.eeprom().bytes[..16].iter().all(|&b| b == 0xff));
}
