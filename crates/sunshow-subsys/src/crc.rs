//! `crc`: 省 ROM（64 バイト 4-bit ニブルテーブル方式）の IEEE 802.3 CRC-32 計算基盤。
//!
//! 従来の 256 エントリテーブル（1,024 B ROM）の代わりに 16 エントリ（64 B ROM）の
//! Karl Malbrain 方式ニブルルックアップを採用し、最小 ROM フットプリントを維持したまま
//! Flash NVS レコード、リングログ、および OTA ファームウェア検証に高速なストリーミング CRC-32 を提供する。

/// IEEE 802.3 反射多項式 `0xEDB8_8320` に基づく 16 エントリ（64 B）ニブルテーブル。
const CRC32_NIBBLE_TABLE: [u32; 16] = [
    0x0000_0000,
    0x1DB7_1064,
    0x3B6E_20C8,
    0x26D9_30AC,
    0x76DC_4190,
    0x6B6B_51F4,
    0x4DB2_6158,
    0x5005_713C,
    0xEDB8_8320,
    0xF00F_9344,
    0xD6D6_A3E8,
    0xCB61_B38C,
    0x9B64_C2B0,
    0x86D3_D2D4,
    0xA00A_E278,
    0xBDBD_F21C,
];

/// ストリーミング（チャンク分割）対応の IEEE 802.3 CRC-32 ハッシャ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crc32Hasher {
    state: u32,
}

impl Default for Crc32Hasher {
    fn default() -> Self {
        Self::new()
    }
}

impl Crc32Hasher {
    /// 初期状態（`0xFFFF_FFFF`）の CRC-32 ハッシャを生成する。
    #[inline]
    pub const fn new() -> Self {
        Self {
            state: 0xFFFF_FFFF,
        }
    }

    /// バイト列を追加投入して内部 CRC 状態を更新する（`const fn` でも利用可能）。
    #[inline]
    pub const fn update_const(mut self, bytes: &[u8]) -> Self {
        let mut i = 0;
        while i < bytes.len() {
            let b = bytes[i] as u32;
            let idx_lo = ((self.state ^ b) & 0x0F) as usize;
            self.state = (self.state >> 4) ^ CRC32_NIBBLE_TABLE[idx_lo];
            let idx_hi = ((self.state ^ (b >> 4)) & 0x0F) as usize;
            self.state = (self.state >> 4) ^ CRC32_NIBBLE_TABLE[idx_hi];
            i += 1;
        }
        self
    }

    /// バイト列を追加投入して内部 CRC 状態を更新する。
    #[inline]
    pub fn update(&mut self, bytes: &[u8]) {
        *self = self.update_const(bytes);
    }

    /// 最終 XOR（`^ 0xFFFF_FFFF`）を適用した 32-bit CRC 値を返す。
    #[inline]
    pub const fn finalize(&self) -> u32 {
        self.state ^ 0xFFFF_FFFF
    }
}

/// 単一スライスに対する IEEE 802.3 CRC-32 を一括計算する（`const` 文脈でも評価可能）。
#[inline]
pub const fn crc32_ieee(bytes: &[u8]) -> u32 {
    Crc32Hasher::new().update_const(bytes).finalize()
}

/// CRC-8/SMBUS（多項式 `0x07`、MSB 先頭、最終 XOR なし）を計算する（`const` 文脈対応）。
///
/// デバッグプローブ・メールボックス等の小容量フレーム検証に共用する。
#[inline]
pub const fn crc8_smbus(mut crc: u8, bytes: &[u8]) -> u8 {
    let mut i = 0;
    while i < bytes.len() {
        crc ^= bytes[i];
        let mut bit = 0;
        while bit < 8 {
            crc = (crc << 1) ^ if (crc & 0x80) != 0 { 0x07 } else { 0 };
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// CRC-16/CCITT-FALSE（初期値 `0xFFFF`、多項式 `0x1021`、MSB 先頭、最終 XOR なし）を計算する（`const` 文脈対応）。
#[inline]
pub const fn crc16_ccitt_false(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    let mut i = 0;
    while i < bytes.len() {
        crc ^= (bytes[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc << 1) ^ if (crc & 0x8000) != 0 { 0x1021 } else { 0 };
            bit += 1;
        }
        i += 1;
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ieee_crc32_standard_check_vector_and_streaming() {
        // IEEE 802.3 標準チェック値: ASCII "123456789" -> 0xCBF4_3926
        assert_eq!(crc32_ieee(b""), 0x0000_0000);
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);

        // 任意境界でのチャンク分割ストリーミング更新でも完全に同一の結果になること
        let mut hasher = Crc32Hasher::new();
        hasher.update(b"123");
        hasher.update(b"");
        hasher.update(b"4567");
        hasher.update(b"89");
        assert_eq!(hasher.finalize(), 0xCBF4_3926);
    }

    #[test]
    fn crc8_and_crc16_standard_check_vectors() {
        assert_eq!(crc8_smbus(0, b""), 0x00);
        assert_eq!(crc8_smbus(0, b"123456789"), 0xF4);
        assert_eq!(crc16_ccitt_false(b""), 0xFFFF);
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
    }
}
