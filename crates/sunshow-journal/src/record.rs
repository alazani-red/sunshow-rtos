//! 1 バイト値を独立した固定長の面に巡回して保存する。
//! 面数が違う記録を部分的に復元しないように、面数を含む形式番号も CRC の対象にする。

pub const SLOT_BYTES: usize = 8;
pub type Slot = [u8; SLOT_BYTES];
pub const COMMIT_OFFSET: usize = SLOT_BYTES - 1;
pub const COMMITTED: u8 = 0xa5;
const PENDING: u8 = 0x5a;

/// 値の識別子と有効な表現は利用側が決める。
pub trait Value: Copy {
    const TAG: u8;
    fn encode(self) -> u8;
    fn decode(byte: u8) -> Option<Self>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<V> {
    pub index: usize,
    pub value: V,
    pub generation: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Corrupt,
    Conflict,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Prepared {
    pub index: usize,
    pub bytes: Slot,
}

// 16 bit 世代の周回前後でも次の面が一意に決まる。2 面は従来の形式 1。
const fn format<const N: usize>() -> u8 {
    const { assert!(matches!(N, 2 | 4 | 8 | 16)) }
    (N / 2) as u8
}

fn index<const N: usize>(generation: u16) -> usize {
    usize::from(generation) & (N - 1)
}

/// 記録の検査に使う CRC-16（初期値 0xffff、多項式 0x1021、MSB 先頭、最終 XOR なし）。
/// 対象バイト列と CRC の格納順は各記録形式で決める。
pub const fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xffff_u16;
    let mut i = 0;
    while i < data.len() {
        crc ^= (data[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// 確定済みの全世代が、番号の周回を含めて連続することを確認する。
/// 破損・矛盾のある面を無視して古い値に戻ることはしない。
pub fn load<V: Value, const N: usize>(slots: &[Slot; N]) -> Result<Option<Record<V>>, Fault> {
    let mut newest: Option<Record<V>> = None;
    let mut count = 0u16;
    let mut span = 0u16;
    let mut pending = N;
    for (i, slot) in slots.iter().enumerate() {
        if slot[COMMIT_OFFSET] == PENDING {
            if pending != N {
                return Err(Fault::Conflict);
            }
            pending = i;
            continue;
        }
        if *slot == [0xff; SLOT_BYTES] {
            continue;
        }
        let [tag, version, lo, hi, byte, a, b, COMMITTED] = *slot else {
            return Err(Fault::Corrupt);
        };
        if tag != V::TAG
            || version != format::<N>()
            || crc16(&slot[..5]) != u16::from_le_bytes([a, b])
        {
            return Err(Fault::Corrupt);
        }
        let value = V::decode(byte).ok_or(Fault::Corrupt)?;
        let generation = u16::from_le_bytes([lo, hi]);
        if i != index::<N>(generation) {
            return Err(Fault::Conflict);
        }
        count += 1;
        if let Some(top) = newest {
            let delta = generation.wrapping_sub(top.generation);
            if delta < N as u16 {
                span += delta;
            } else {
                let age = top.generation.wrapping_sub(generation);
                if age >= N as u16 {
                    return Err(Fault::Conflict);
                }
                span = span.max(age);
                continue;
            }
        }
        newest = Some(Record {
            index: i,
            value,
            generation,
        });
    }
    // 各世代の面は一意なので、最古～最新の幅と件数が一致すれば欠番はない。
    if count != 0 && span + 1 != count {
        return Err(Fault::Conflict);
    }
    let next = newest.map_or(0, |r| r.generation.wrapping_add(1));
    if pending != N && pending != index::<N>(next) {
        return Err(Fault::Conflict);
    }
    // 消去済みの面が残っているのは初回の周回だけ。世代 0 から始まる。
    if count + u16::from(pending != N) < N as u16 && next != count {
        return Err(Fault::Conflict);
    }
    Ok(newest)
}

/// 中断した記録の扱いは利用側が決める。
pub fn interrupted<const N: usize>(slots: &[Slot; N]) -> bool {
    slots.iter().any(|slot| slot[COMMIT_OFFSET] == PENDING)
}

/// load の成功値から次の記録を作る。確定印は準備中の状態。
pub fn prepare<V: Value, const N: usize>(previous: Option<Record<V>>, value: V) -> Prepared {
    let generation = previous.map_or(0, |r| r.generation.wrapping_add(1));
    let [lo, hi] = generation.to_le_bytes();
    let mut bytes = [V::TAG, format::<N>(), lo, hi, value.encode(), 0, 0, PENDING];
    let crc = crc16(&bytes[..5]);
    bytes[5..7].copy_from_slice(&crc.to_le_bytes());
    Prepared {
        index: index::<N>(generation),
        bytes,
    }
}
