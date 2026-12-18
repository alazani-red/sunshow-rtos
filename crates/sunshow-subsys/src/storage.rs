//! `storage`: 電源断安全な不揮発 Key-Value ストレージ（[`NvsStore`]）および
//! 循環追記リングログ（[`FlashRingLog`]）。
//!
//! - Zephyr `NVS` / `ZMS` および `FCB`（Flash Circular Buffer）に相当する機能を、`#![no_std]`・`no-alloc`・`no-panic` で実装。
//! - すべてのヘッダとレコードを **16 バイト境界** に整列させ、同一 16B ブロックへの消去なし二重書きを一切行わないため、
//!   1B 粒度の外部 SPI NOR Flash から **128-bit (16B) ECC 付き内蔵 Flash（STM32U5 等）** までそのまま安全に動作する。
//! - ペイロード書き込み完了後に CRC-32 付きレコードヘッダをコミットし、GC（コンパクション）時も予備セクタへの
//!   全有効キー退避完了後に `retired_gen` 付き新セクタヘッダをコミットしてから旧セクタを消去するため、
//!   任意のタイミングで電源断が発生しても旧正常データが破壊されない。

use crate::crc::{Crc32Hasher, crc32_ieee};
use sunshow_hal::{HalError, NorFlash};

/// Flash ブロック整列単位（STM32U5 等の 128-bit Quad-Word ECC 内蔵 Flash とも互換な 16B）。
const BLOCK_ALIGN: usize = 16;

const NVS_SECTOR_MAGIC: u32 = 0x534E_5653; // "SNVS"
const NVS_RECORD_MAGIC: u32 = 0x4E56_5243; // "NVRC"
const NVS_FLAG_TOMBSTONE: u16 = 0x8000;
const NVS_LEN_MASK: u16 = 0x3FFF;

const FCB_SECTOR_MAGIC: u32 = 0x5346_4342; // "SFCB"
const FCB_ENTRY_MAGIC: u32 = 0x4643_4245; // "FCBE"

/// 不揮発ストレージおよびリングログ操作のエラー型。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StorageError {
    /// 下位 Flash HAL エラー。
    Hal(HalError),
    /// セクタ数不足（2 セクタ未満）、書き込み粒度超過（> 16B）、またはセクタ容量不足。
    InvalidGeometry,
    /// キー `0xFFFF`（未書込 Flash と予約衝突）が指定された。
    InvalidKey,
    /// 値またはエントリ長がコンパイル時上限（`MAX_VALUE_LEN` / `MAX_ENTRY_LEN`）を超えている。
    ValueTooLarge,
    /// 呼び出し側の読み出しバッファが格納値より小さい。
    BufferTooSmall,
    /// 有効キー数上限または GC 後も空き容量が不足している。
    StorageFull,
    /// 有効なフォーマット済みセクタが存在しない。
    Unformatted,
    /// 読み出しデータの CRC-32 検証に失敗した。
    Corrupted,
}

impl From<HalError> for StorageError {
    fn from(e: HalError) -> Self {
        Self::Hal(e)
    }
}

#[inline]
const fn align_up_16(len: usize) -> usize {
    (len + (BLOCK_ALIGN - 1)) & !(BLOCK_ALIGN - 1)
}

#[inline]
fn is_all_ff(bytes: &[u8]) -> bool {
    bytes.iter().all(|&b| b == 0xFF)
}

fn validate_flash_geometry<F: NorFlash>(
    flash: &F,
    max_sectors: usize,
    min_record_span: usize,
) -> Result<(usize, usize), StorageError> {
    let erase_sz = flash.erase_size();
    let wg = flash.write_granularity();
    let cap = flash.capacity();
    if erase_sz < BLOCK_ALIGN * 4
        || !erase_sz.is_multiple_of(BLOCK_ALIGN)
        || wg == 0
        || wg > BLOCK_ALIGN
        || !BLOCK_ALIGN.is_multiple_of(wg)
        || !cap.is_multiple_of(erase_sz)
    {
        return Err(StorageError::InvalidGeometry);
    }
    let sector_count = cap / erase_sz;
    if sector_count < 2 || sector_count > max_sectors || erase_sz < BLOCK_ALIGN + min_record_span {
        return Err(StorageError::InvalidGeometry);
    }
    Ok((erase_sz, sector_count))
}

#[derive(Debug, Clone, Copy)]
struct KeyIndexEntry {
    key: u16,
    value_len: u16,
    record_offset: u32,
    sequence: u32,
}

#[derive(Debug, Clone, Copy)]
struct NvsSectorMeta {
    sector_idx: usize,
    generation: u32,
    write_cursor: u32,
}

/// 電源断安全・自動ガベージコレクション（コンパクション）付きの不揮発 Key-Value ストア（Zephyr `NVS` 相当）。
///
/// - `MAX_VALUE_LEN`: 1 キーあたりの最大値バイト長（16B 単位に切り上げて格納）
/// - `MAX_KEYS`: 同時に保持可能な最大ユニークキー数
/// - `MAX_SECTORS`: パーティション内の最大セクタ数（実セクタ数は `2..=MAX_SECTORS`）
pub struct NvsStore<
    const MAX_VALUE_LEN: usize = 64,
    const MAX_KEYS: usize = 32,
    const MAX_SECTORS: usize = 8,
> {
    erase_size: usize,
    sector_count: usize,
    active_sectors: [Option<NvsSectorMeta>; MAX_SECTORS],
    active_count: usize,
    index: [Option<KeyIndexEntry>; MAX_KEYS],
    next_generation: u32,
    next_sequence: u32,
}

impl<const MAX_VALUE_LEN: usize, const MAX_KEYS: usize, const MAX_SECTORS: usize>
    NvsStore<MAX_VALUE_LEN, MAX_KEYS, MAX_SECTORS>
{
    fn check_params<F: NorFlash>(flash: &F) -> Result<(usize, usize), StorageError> {
        if MAX_VALUE_LEN == 0
            || MAX_VALUE_LEN > NVS_LEN_MASK as usize
            || MAX_KEYS == 0
            || MAX_SECTORS < 2
        {
            return Err(StorageError::InvalidGeometry);
        }
        let min_rec = BLOCK_ALIGN + align_up_16(MAX_VALUE_LEN);
        validate_flash_geometry(flash, MAX_SECTORS, min_rec)
    }

    /// パーティション全体を消去し、セクタ 0 を世代 1 として初期フォーマットした上でマウントする。
    pub fn format<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        let (erase_size, sector_count) = Self::check_params(flash)?;
        flash.erase(0, (erase_size * sector_count) as u32)?;
        Self::write_sector_header(flash, 0, 1, 0)?;

        let mut active_sectors = [None; MAX_SECTORS];
        active_sectors[0] = Some(NvsSectorMeta {
            sector_idx: 0,
            generation: 1,
            write_cursor: BLOCK_ALIGN as u32,
        });

        Ok(Self {
            erase_size,
            sector_count,
            active_sectors,
            active_count: 1,
            index: [None; MAX_KEYS],
            next_generation: 2,
            next_sequence: 1,
        })
    }

    /// フォーマット済みのパーティションをマウントする。未フォーマット（白紙 Flash）の場合は自動的に `format` する。
    pub fn mount_or_format<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        match Self::mount(flash) {
            Ok(store) => Ok(store),
            Err(StorageError::Unformatted) => Self::format(flash),
            Err(e) => Err(e),
        }
    }

    /// 既存のパーティションを走査して最新有効キーのインデックスを復元し、GC 途中の旧退避完了セクタがあれば回収する。
    pub fn mount<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        let (erase_size, sector_count) = Self::check_params(flash)?;

        #[derive(Clone, Copy)]
        struct RawSec {
            idx: usize,
            gen_no: u32,
            retired_gen: u32,
        }

        let mut found: [Option<RawSec>; MAX_SECTORS] = [None; MAX_SECTORS];
        let mut found_count = 0usize;

        for idx in 0..sector_count {
            let base = (idx * erase_size) as u32;
            if let Some((gen_no, retired_gen)) = Self::read_sector_header(flash, base)? {
                found[found_count] = Some(RawSec {
                    idx,
                    gen_no,
                    retired_gen,
                });
                found_count += 1;
            }
        }

        if found_count == 0 {
            return Err(StorageError::Unformatted);
        }

        // 新セクタが `retired_gen > 0` を持ってコミット済みの場合、その世代の旧セクタは GC 完了直後・消去前の残骸なので消去回収する
        let mut retired_list = [0u32; MAX_SECTORS];
        let mut retired_len = 0usize;
        for item in found.iter().take(found_count).flatten() {
            if item.retired_gen != 0 {
                retired_list[retired_len] = item.retired_gen;
                retired_len += 1;
            }
        }

        let mut valid_secs: [Option<RawSec>; MAX_SECTORS] = [None; MAX_SECTORS];
        let mut valid_len = 0usize;
        for item in found.iter().take(found_count).flatten() {
            let is_retired = retired_list[..retired_len].contains(&item.gen_no);
            if is_retired {
                let base = (item.idx * erase_size) as u32;
                flash.erase(base, erase_size as u32)?;
            } else {
                valid_secs[valid_len] = Some(*item);
                valid_len += 1;
            }
        }

        if valid_len == 0 {
            return Err(StorageError::Unformatted);
        }

        // 世代番号の昇順（古い順 -> 新しい順）に整列
        for i in 0..valid_len {
            for j in (i + 1)..valid_len {
                if let (Some(a), Some(b)) = (valid_secs[i], valid_secs[j])
                    && b.gen_no < a.gen_no
                {
                    valid_secs.swap(i, j);
                }
            }
        }

        // 常に最低 1 セクタは Spare として残す必要があるため、万一全セクタにヘッダがある異常状態は超過最古を退避対象にする
        if valid_len >= sector_count {
            return Err(StorageError::Corrupted);
        }

        let mut store = Self {
            erase_size,
            sector_count,
            active_sectors: [None; MAX_SECTORS],
            active_count: 0,
            index: [None; MAX_KEYS],
            next_generation: 1,
            next_sequence: 1,
        };

        for item in valid_secs.iter().take(valid_len).flatten() {
            if item.gen_no >= store.next_generation {
                store.next_generation = item.gen_no.saturating_add(1);
            }
            let write_cursor = store.scan_sector_records(flash, item.idx)?;
            store.active_sectors[store.active_count] = Some(NvsSectorMeta {
                sector_idx: item.idx,
                generation: item.gen_no,
                write_cursor,
            });
            store.active_count += 1;
        }

        Ok(store)
    }

    /// 指定キー `key` の最新値を `out` へ読み出し、書き込んだ実バイト長 `Some(len)` を返す（未登録または削除済みなら `None`）。
    pub fn get<F: NorFlash>(
        &self,
        flash: &mut F,
        key: u16,
        out: &mut [u8],
    ) -> Result<Option<usize>, StorageError> {
        if key == 0xFFFF {
            return Err(StorageError::InvalidKey);
        }
        let Some(entry) = self.find_index(key) else {
            return Ok(None);
        };
        let len = entry.value_len as usize;
        if out.len() < len {
            return Err(StorageError::BufferTooSmall);
        }

        let mut hdr = [0u8; BLOCK_ALIGN];
        flash.read(entry.record_offset, &mut hdr)?;
        let mut val_buf = [0u8; MAX_VALUE_LEN];
        if len > 0 {
            let aligned = align_up_16(len);
            let mut blk = [0u8; BLOCK_ALIGN];
            let mut copied = 0usize;
            while copied < aligned {
                flash.read(
                    entry.record_offset + (BLOCK_ALIGN + copied) as u32,
                    &mut blk,
                )?;
                let take = (len - copied).min(BLOCK_ALIGN);
                val_buf[copied..copied + take].copy_from_slice(&blk[..take]);
                copied += BLOCK_ALIGN;
            }
        }

        let expected_crc = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        let mut hasher = Crc32Hasher::new();
        hasher.update(&hdr[..12]);
        hasher.update(&val_buf[..len]);
        if hasher.finalize() != expected_crc {
            return Err(StorageError::Corrupted);
        }

        out[..len].copy_from_slice(&val_buf[..len]);
        Ok(Some(len))
    }

    /// 指定キー `key` に値 `value` を電源断安全に書き込む（空き不足時は自動 GC コンパクションを実行する）。
    pub fn set<F: NorFlash>(
        &mut self,
        flash: &mut F,
        key: u16,
        value: &[u8],
    ) -> Result<(), StorageError> {
        if key == 0xFFFF {
            return Err(StorageError::InvalidKey);
        }
        if value.len() > MAX_VALUE_LEN {
            return Err(StorageError::ValueTooLarge);
        }
        if self.find_index(key).is_none() && self.count_live_keys() >= MAX_KEYS {
            return Err(StorageError::StorageFull);
        }

        let needed = BLOCK_ALIGN + align_up_16(value.len());
        self.ensure_writable_space(flash, needed)?;
        let rec_offset = self.append_raw_record(flash, key, false, value)?;
        self.upsert_index(KeyIndexEntry {
            key,
            value_len: value.len() as u16,
            record_offset: rec_offset,
            sequence: self.next_sequence - 1,
        })
    }

    /// 指定キー `key` を電源断安全に削除（Tombstone レコード追記）する。キーが存在した場合は `Ok(true)` を返す。
    pub fn delete<F: NorFlash>(
        &mut self,
        flash: &mut F,
        key: u16,
    ) -> Result<bool, StorageError> {
        if key == 0xFFFF {
            return Err(StorageError::InvalidKey);
        }
        if self.find_index(key).is_none() {
            return Ok(false);
        }
        self.ensure_writable_space(flash, BLOCK_ALIGN)?;
        let _ = self.append_raw_record(flash, key, true, &[])?;
        self.remove_index(key);
        Ok(true)
    }

    /// 現在有効なユニークキーの登録件数を返す。
    pub fn live_key_count(&self) -> usize {
        self.count_live_keys()
    }

    /// 最新アクティブセクタの世代番号（GC・ローテーション回数の指標）を返す。
    pub fn latest_generation(&self) -> u32 {
        if self.active_count == 0 {
            0
        } else {
            self.active_sectors[self.active_count - 1]
                .map(|s| s.generation)
                .unwrap_or(0)
        }
    }

    fn write_sector_header<F: NorFlash>(
        flash: &mut F,
        sector_base: u32,
        generation: u32,
        retired_gen: u32,
    ) -> Result<(), StorageError> {
        let mut hdr = [0u8; BLOCK_ALIGN];
        hdr[0..4].copy_from_slice(&NVS_SECTOR_MAGIC.to_le_bytes());
        hdr[4..8].copy_from_slice(&generation.to_le_bytes());
        hdr[8..12].copy_from_slice(&retired_gen.to_le_bytes());
        let crc = crc32_ieee(&hdr[0..12]);
        hdr[12..16].copy_from_slice(&crc.to_le_bytes());
        flash.write(sector_base, &hdr)?;
        Ok(())
    }

    fn read_sector_header<F: NorFlash>(
        flash: &mut F,
        sector_base: u32,
    ) -> Result<Option<(u32, u32)>, StorageError> {
        let mut hdr = [0u8; BLOCK_ALIGN];
        flash.read(sector_base, &mut hdr)?;
        if is_all_ff(&hdr) {
            return Ok(None);
        }
        let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
        if magic != NVS_SECTOR_MAGIC {
            return Ok(None);
        }
        let gen_no = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
        let retired = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        let stored_crc = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        if gen_no == 0 || crc32_ieee(&hdr[0..12]) != stored_crc {
            return Ok(None);
        }
        Ok(Some((gen_no, retired)))
    }

    /// セクタ内のレコードを走査してインデックスを更新し、次回安全に追記可能なセクタ内相対 `write_cursor` を返す。
    /// 電源断で途中まで書き込まれた不完全ブロック（非 `0xFF` 残骸）がある場合も、それより後ろの未書込境界までカーソルを進める。
    fn scan_sector_records<F: NorFlash>(
        &mut self,
        flash: &mut F,
        sector_idx: usize,
    ) -> Result<u32, StorageError> {
        let sector_base = (sector_idx * self.erase_size) as u32;
        let mut rel_off = BLOCK_ALIGN;
        let mut safe_cursor = BLOCK_ALIGN;

        while rel_off + BLOCK_ALIGN <= self.erase_size {
            let mut hdr = [0u8; BLOCK_ALIGN];
            flash.read(sector_base + rel_off as u32, &mut hdr)?;

            if is_all_ff(&hdr) {
                rel_off += BLOCK_ALIGN;
                continue;
            }

            // 非 0xFF ブロックが存在するため、最低でもこのブロックの次までは使用済み
            if rel_off + BLOCK_ALIGN > safe_cursor {
                safe_cursor = rel_off + BLOCK_ALIGN;
            }

            let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
            let key = u16::from_le_bytes([hdr[4], hdr[5]]);
            let flags_len = u16::from_le_bytes([hdr[6], hdr[7]]);
            let seq = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
            let stored_crc = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);

            let is_tombstone = (flags_len & NVS_FLAG_TOMBSTONE) != 0;
            let has_reserved_bit = (flags_len & 0x4000) != 0;
            let val_len = (flags_len & NVS_LEN_MASK) as usize;
            let aligned_val = align_up_16(val_len);

            if magic != NVS_RECORD_MAGIC
                || key == 0xFFFF
                || has_reserved_bit
                || val_len > MAX_VALUE_LEN
                || (is_tombstone && val_len != 0)
                || rel_off + BLOCK_ALIGN + aligned_val > self.erase_size
            {
                rel_off += BLOCK_ALIGN;
                continue;
            }

            let mut val_buf = [0u8; MAX_VALUE_LEN];
            if val_len > 0 {
                let mut blk = [0u8; BLOCK_ALIGN];
                let mut copied = 0usize;
                while copied < aligned_val {
                    flash.read(
                        sector_base + (rel_off + BLOCK_ALIGN + copied) as u32,
                        &mut blk,
                    )?;
                    if !is_all_ff(&blk) {
                        let end_blk = rel_off + BLOCK_ALIGN + copied + BLOCK_ALIGN;
                        if end_blk > safe_cursor {
                            safe_cursor = end_blk;
                        }
                    }
                    let take = (val_len - copied).min(BLOCK_ALIGN);
                    val_buf[copied..copied + take].copy_from_slice(&blk[..take]);
                    copied += BLOCK_ALIGN;
                }
            }

            let mut hasher = Crc32Hasher::new();
            hasher.update(&hdr[0..12]);
            hasher.update(&val_buf[..val_len]);
            if hasher.finalize() != stored_crc {
                // ペイロードまたはヘッダ書き込み途中で電源断になった不完全レコードは破棄し、旧正常値を保持する
                rel_off += BLOCK_ALIGN;
                continue;
            }

            let rec_abs_offset = sector_base + rel_off as u32;
            let rec_end = rel_off + BLOCK_ALIGN + aligned_val;
            if rec_end > safe_cursor {
                safe_cursor = rec_end;
            }

            if seq >= self.next_sequence {
                self.next_sequence = seq.saturating_add(1);
            }

            if is_tombstone {
                self.remove_index(key);
            } else {
                self.upsert_index(KeyIndexEntry {
                    key,
                    value_len: val_len as u16,
                    record_offset: rec_abs_offset,
                    sequence: seq,
                })?;
            }

            rel_off = rec_end;
        }

        Ok(safe_cursor as u32)
    }

    fn ensure_writable_space<F: NorFlash>(
        &mut self,
        flash: &mut F,
        needed_bytes: usize,
    ) -> Result<(), StorageError> {
        if self.active_count == 0 {
            return Err(StorageError::Unformatted);
        }
        let tail = self.active_sectors[self.active_count - 1].ok_or(StorageError::Corrupted)?;
        if (tail.write_cursor as usize) + needed_bytes <= self.erase_size {
            return Ok(());
        }

        // まだ予備以外の空きセクタ枠がある場合は、新規セクタを有効化して追記先に追加
        if self.active_count < self.sector_count - 1 {
            let next_idx = self.find_unused_sector_index()?;
            let base = (next_idx * self.erase_size) as u32;
            flash.erase(base, self.erase_size as u32)?;
            let gen_no = self.next_generation;
            self.next_generation = self.next_generation.saturating_add(1);
            Self::write_sector_header(flash, base, gen_no, 0)?;
            self.active_sectors[self.active_count] = Some(NvsSectorMeta {
                sector_idx: next_idx,
                generation: gen_no,
                write_cursor: BLOCK_ALIGN as u32,
            });
            self.active_count += 1;
            return Ok(());
        }

        // アクティブセクタが上限 (`sector_count - 1`) に達しているため、最古セクタを Spare セクタへ電源断安全に GC 退避する
        // (1 回の GC で最古セクタにゴミしか無かった場合等も考慮し最大 sector_count 回まで試行可能)
        for _ in 0..self.sector_count {
            self.compact_oldest_sector(flash)?;
            let new_tail =
                self.active_sectors[self.active_count - 1].ok_or(StorageError::Corrupted)?;
            if (new_tail.write_cursor as usize) + needed_bytes <= self.erase_size {
                return Ok(());
            }
        }

        Err(StorageError::StorageFull)
    }

    /// 電源断安全なガベージコレクション（コンパクション）：
    /// 1. 予備（Spare）セクタを消去（まだセクタヘッダは書かない）
    /// 2. 最古セクタ（`active_sectors[0]`）上に存在する現在有効な最新レコードのみを予備セクタへ退避コピー
    /// 3. 全コピー完了後に `retired_gen = oldest.generation` を持つセクタヘッダを予備セクタ先頭へコミット
    /// 4. 旧最古セクタを消去して新しい予備セクタへ戻し、RAM インデックスを新オフセットへ切り替える
    fn compact_oldest_sector<F: NorFlash>(&mut self, flash: &mut F) -> Result<(), StorageError> {
        let spare_idx = self.find_unused_sector_index()?;
        let spare_base = (spare_idx * self.erase_size) as u32;
        flash.erase(spare_base, self.erase_size as u32)?;

        let oldest = self.active_sectors[0].ok_or(StorageError::Corrupted)?;
        let oldest_start = (oldest.sector_idx * self.erase_size) as u32;
        let oldest_end = oldest_start + self.erase_size as u32;

        let mut cursor = BLOCK_ALIGN as u32;
        let mut relocated_offsets = [0u32; MAX_KEYS];

        for (slot_i, maybe_entry) in self.index.iter().enumerate() {
            let Some(entry) = maybe_entry else {
                continue;
            };
            if entry.record_offset < oldest_start || entry.record_offset >= oldest_end {
                continue;
            }

            let val_len = entry.value_len as usize;
            let rec_span = (BLOCK_ALIGN + align_up_16(val_len)) as u32;
            if (cursor + rec_span) as usize > self.erase_size {
                return Err(StorageError::StorageFull);
            }

            let mut val_buf = [0u8; MAX_VALUE_LEN];
            let read_len = self
                .get(flash, entry.key, &mut val_buf[..val_len])?
                .ok_or(StorageError::Corrupted)?;
            let new_abs = spare_base + cursor;
            Self::write_record_at(
                flash,
                new_abs,
                entry.key,
                false,
                entry.sequence,
                &val_buf[..read_len],
            )?;
            relocated_offsets[slot_i] = new_abs;
            cursor += rec_span;
        }

        // 全有効レコードの退避が完了してから初めて新セクタヘッダをコミットする（電源断アトミック切替点）
        let new_gen = self.next_generation;
        self.next_generation = self.next_generation.saturating_add(1);
        Self::write_sector_header(flash, spare_base, new_gen, oldest.generation)?;

        // 旧最古セクタを消去して新たな Spare セクタへ解放する
        flash.erase(oldest_start, self.erase_size as u32)?;

        // RAM 上のインデックスオフセットおよびアクティブセクタ配列を更新
        for (slot_i, maybe_entry) in self.index.iter_mut().enumerate() {
            if relocated_offsets[slot_i] != 0
                && let Some(entry) = maybe_entry
            {
                entry.record_offset = relocated_offsets[slot_i];
            }
        }

        for i in 0..(self.active_count - 1) {
            self.active_sectors[i] = self.active_sectors[i + 1];
        }
        self.active_sectors[self.active_count - 1] = Some(NvsSectorMeta {
            sector_idx: spare_idx,
            generation: new_gen,
            write_cursor: cursor,
        });

        Ok(())
    }

    fn append_raw_record<F: NorFlash>(
        &mut self,
        flash: &mut F,
        key: u16,
        tombstone: bool,
        value: &[u8],
    ) -> Result<u32, StorageError> {
        let tail = self.active_sectors[self.active_count - 1]
            .as_mut()
            .ok_or(StorageError::Corrupted)?;
        let abs_offset = (tail.sector_idx * self.erase_size) as u32 + tail.write_cursor;
        let seq = self.next_sequence;
        self.next_sequence = self.next_sequence.saturating_add(1);

        let span = (BLOCK_ALIGN + align_up_16(value.len())) as u32;
        // 万一書込途中でエラーが起きても同じ領域を二重書きしないよう先にカーソルを進める
        tail.write_cursor += span;

        Self::write_record_at(flash, abs_offset, key, tombstone, seq, value)?;
        Ok(abs_offset)
    }

    /// ペイロード（16B パディングブロック群）を先に書き込み、最後に 16B レコードヘッダをコミットする。
    fn write_record_at<F: NorFlash>(
        flash: &mut F,
        abs_offset: u32,
        key: u16,
        tombstone: bool,
        sequence: u32,
        value: &[u8],
    ) -> Result<(), StorageError> {
        // 1. ペイロードを 16B 整列ブロック単位で先に書き込む
        let mut written = 0usize;
        while written < value.len() {
            let mut blk = [0xFFu8; BLOCK_ALIGN];
            let take = (value.len() - written).min(BLOCK_ALIGN);
            blk[..take].copy_from_slice(&value[written..written + take]);
            flash.write(abs_offset + (BLOCK_ALIGN + written) as u32, &blk)?;
            written += BLOCK_ALIGN;
        }

        // 2. メタデータ + ペイロード全体の CRC-32 を含む 16B ヘッダを最後にコミットする
        let flags_len = if tombstone {
            NVS_FLAG_TOMBSTONE
        } else {
            value.len() as u16
        };
        let mut hdr = [0u8; BLOCK_ALIGN];
        hdr[0..4].copy_from_slice(&NVS_RECORD_MAGIC.to_le_bytes());
        hdr[4..6].copy_from_slice(&key.to_le_bytes());
        hdr[6..8].copy_from_slice(&flags_len.to_le_bytes());
        hdr[8..12].copy_from_slice(&sequence.to_le_bytes());

        let mut hasher = Crc32Hasher::new();
        hasher.update(&hdr[0..12]);
        hasher.update(value);
        let crc = hasher.finalize();
        hdr[12..16].copy_from_slice(&crc.to_le_bytes());

        flash.write(abs_offset, &hdr)?;
        Ok(())
    }

    fn find_unused_sector_index(&self) -> Result<usize, StorageError> {
        for candidate in 0..self.sector_count {
            let used = self.active_sectors[..self.active_count]
                .iter()
                .flatten()
                .any(|s| s.sector_idx == candidate);
            if !used {
                return Ok(candidate);
            }
        }
        Err(StorageError::StorageFull)
    }

    fn find_index(&self, key: u16) -> Option<KeyIndexEntry> {
        self.index
            .iter()
            .flatten()
            .find(|e| e.key == key)
            .copied()
    }

    fn count_live_keys(&self) -> usize {
        self.index.iter().filter(|s| s.is_some()).count()
    }

    fn upsert_index(&mut self, entry: KeyIndexEntry) -> Result<(), StorageError> {
        for slot in &mut self.index {
            if let Some(existing) = slot
                && existing.key == entry.key
            {
                if entry.sequence >= existing.sequence {
                    *existing = entry;
                }
                return Ok(());
            }
        }
        for slot in &mut self.index {
            if slot.is_none() {
                *slot = Some(entry);
                return Ok(());
            }
        }
        Err(StorageError::StorageFull)
    }

    fn remove_index(&mut self, key: u16) {
        for slot in &mut self.index {
            if let Some(existing) = slot
                && existing.key == key
            {
                *slot = None;
                return;
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct FcbSectorMeta {
    sector_idx: usize,
    sector_seq: u32,
    write_cursor: u32,
}

/// 電源断安全な Flash 循環追記リングログ（Zephyr `FCB` — Flash Circular Buffer 相当）。
///
/// クラッシュダンプ履歴やイベント監査ログを通しシーケンス番号＋CRC-32 付きで循環記録し、
/// パーティション満杯時は最古セクタのみを消去してローテーションする。
pub struct FlashRingLog<const MAX_ENTRY_LEN: usize = 64, const MAX_SECTORS: usize = 8> {
    erase_size: usize,
    sector_count: usize,
    sectors: [Option<FcbSectorMeta>; MAX_SECTORS],
    active_count: usize,
    next_sector_seq: u32,
    next_entry_seq: u32,
    latest_entry_offset: Option<u32>,
    valid_entries: usize,
}

impl<const MAX_ENTRY_LEN: usize, const MAX_SECTORS: usize>
    FlashRingLog<MAX_ENTRY_LEN, MAX_SECTORS>
{
    fn check_params<F: NorFlash>(flash: &F) -> Result<(usize, usize), StorageError> {
        if MAX_ENTRY_LEN == 0 || MAX_ENTRY_LEN > u16::MAX as usize || MAX_SECTORS < 2 {
            return Err(StorageError::InvalidGeometry);
        }
        let min_entry = BLOCK_ALIGN + align_up_16(MAX_ENTRY_LEN);
        validate_flash_geometry(flash, MAX_SECTORS, min_entry)
    }

    /// パーティション全体を消去し、セクタ 0 を初期アクティブセクタとしてフォーマットする。
    pub fn format<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        let (erase_size, sector_count) = Self::check_params(flash)?;
        flash.erase(0, (erase_size * sector_count) as u32)?;
        Self::write_sector_header(flash, 0, 1)?;

        let mut sectors = [None; MAX_SECTORS];
        sectors[0] = Some(FcbSectorMeta {
            sector_idx: 0,
            sector_seq: 1,
            write_cursor: BLOCK_ALIGN as u32,
        });

        Ok(Self {
            erase_size,
            sector_count,
            sectors,
            active_count: 1,
            next_sector_seq: 2,
            next_entry_seq: 1,
            latest_entry_offset: None,
            valid_entries: 0,
        })
    }

    /// 既存リングログをマウントする（白紙未フォーマットの場合は自動フォーマットする）。
    pub fn mount_or_format<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        match Self::mount(flash) {
            Ok(log) => Ok(log),
            Err(StorageError::Unformatted) => Self::format(flash),
            Err(e) => Err(e),
        }
    }

    /// 既存リングログを最古セクタから最新セクタの順に走査してマウントする。
    pub fn mount<F: NorFlash>(flash: &mut F) -> Result<Self, StorageError> {
        let (erase_size, sector_count) = Self::check_params(flash)?;
        let mut found: [Option<(usize, u32)>; MAX_SECTORS] = [None; MAX_SECTORS];
        let mut count = 0usize;

        for idx in 0..sector_count {
            let base = (idx * erase_size) as u32;
            if let Some(sseq) = Self::read_sector_header(flash, base)? {
                found[count] = Some((idx, sseq));
                count += 1;
            }
        }
        if count == 0 {
            return Err(StorageError::Unformatted);
        }

        for i in 0..count {
            for j in (i + 1)..count {
                if let (Some(a), Some(b)) = (found[i], found[j])
                    && b.1 < a.1
                {
                    found.swap(i, j);
                }
            }
        }

        let mut log = Self {
            erase_size,
            sector_count,
            sectors: [None; MAX_SECTORS],
            active_count: 0,
            next_sector_seq: 1,
            next_entry_seq: 1,
            latest_entry_offset: None,
            valid_entries: 0,
        };

        for (idx, sseq) in found.iter().take(count).flatten().copied() {
            if sseq >= log.next_sector_seq {
                log.next_sector_seq = sseq.saturating_add(1);
            }
            let cursor = log.scan_sector(flash, idx, None::<&mut fn(u32, &[u8])>)?;
            log.sectors[log.active_count] = Some(FcbSectorMeta {
                sector_idx: idx,
                sector_seq: sseq,
                write_cursor: cursor,
            });
            log.active_count += 1;
        }

        Ok(log)
    }

    /// 新しいログエントリを末尾へ追記し、割り当てられた通しシーケンス番号（`>= 1`）を返す。
    /// 全セクタが満杯の場合は最古セクタのみを自動消去して循環ローテーションする。
    pub fn append<F: NorFlash>(
        &mut self,
        flash: &mut F,
        payload: &[u8],
    ) -> Result<u32, StorageError> {
        if payload.len() > MAX_ENTRY_LEN {
            return Err(StorageError::ValueTooLarge);
        }
        if self.active_count == 0 {
            return Err(StorageError::Unformatted);
        }

        let span = BLOCK_ALIGN + align_up_16(payload.len());
        let tail = self.sectors[self.active_count - 1].ok_or(StorageError::Corrupted)?;
        if (tail.write_cursor as usize) + span > self.erase_size {
            self.rotate_sector(flash)?;
        }

        let tail_mut = self.sectors[self.active_count - 1]
            .as_mut()
            .ok_or(StorageError::Corrupted)?;
        let abs_offset = (tail_mut.sector_idx * self.erase_size) as u32 + tail_mut.write_cursor;
        tail_mut.write_cursor += span as u32;

        let seq = self.next_entry_seq;
        self.next_entry_seq = self.next_entry_seq.saturating_add(1);

        // 1. ペイロード先行書き込み
        let mut written = 0usize;
        while written < payload.len() {
            let mut blk = [0xFFu8; BLOCK_ALIGN];
            let take = (payload.len() - written).min(BLOCK_ALIGN);
            blk[..take].copy_from_slice(&payload[written..written + take]);
            flash.write(abs_offset + (BLOCK_ALIGN + written) as u32, &blk)?;
            written += BLOCK_ALIGN;
        }

        // 2. CRC-32 付きエントリヘッダをコミット
        let mut hdr = [0u8; BLOCK_ALIGN];
        hdr[0..4].copy_from_slice(&FCB_ENTRY_MAGIC.to_le_bytes());
        hdr[4..8].copy_from_slice(&seq.to_le_bytes());
        hdr[8..10].copy_from_slice(&(payload.len() as u16).to_le_bytes());

        let mut hasher = Crc32Hasher::new();
        hasher.update(&hdr[0..12]);
        hasher.update(payload);
        let crc = hasher.finalize();
        hdr[12..16].copy_from_slice(&crc.to_le_bytes());
        flash.write(abs_offset, &hdr)?;

        self.latest_entry_offset = Some(abs_offset);
        self.valid_entries += 1;
        Ok(seq)
    }

    /// 最新の有効ログエントリを `out` へ読み出し、`Some((entry_seq, payload_len))` を返す（空なら `None`）。
    pub fn read_latest<F: NorFlash>(
        &self,
        flash: &mut F,
        out: &mut [u8],
    ) -> Result<Option<(u32, usize)>, StorageError> {
        let Some(off) = self.latest_entry_offset else {
            return Ok(None);
        };
        let (seq, len, buf) = Self::read_entry_at(flash, off)?;
        if out.len() < len {
            return Err(StorageError::BufferTooSmall);
        }
        out[..len].copy_from_slice(&buf[..len]);
        Ok(Some((seq, len)))
    }

    /// 最古セクタから最新セクタへ時系列順に全有効エントリ `(entry_seq, payload)` を走査し、件数を返す。
    pub fn for_each_entry<F, Cb>(&self, flash: &mut F, mut cb: Cb) -> Result<usize, StorageError>
    where
        F: NorFlash,
        Cb: FnMut(u32, &[u8]),
    {
        let mut visited = 0usize;
        for sec in self.sectors[..self.active_count].iter().flatten() {
            visited += self.visit_sector_entries(flash, sec.sector_idx, &mut cb)?;
        }
        Ok(visited)
    }

    /// 現在リングログ内に保持されている有効エントリ総数を返す。
    pub const fn valid_entry_count(&self) -> usize {
        self.valid_entries
    }

    /// 最新アクティブセクタの通しシーケンス番号（セクタローテーション回数の指標）を返す。
    pub fn latest_sector_sequence(&self) -> u32 {
        if self.active_count == 0 {
            0
        } else {
            self.sectors[self.active_count - 1]
                .map(|s| s.sector_seq)
                .unwrap_or(0)
        }
    }

    fn rotate_sector<F: NorFlash>(&mut self, flash: &mut F) -> Result<(), StorageError> {
        let last_idx = self.sectors[self.active_count - 1]
            .ok_or(StorageError::Corrupted)?
            .sector_idx;

        if self.active_count < self.sector_count {
            let next_idx = (last_idx + 1) % self.sector_count;
            let base = (next_idx * self.erase_size) as u32;
            flash.erase(base, self.erase_size as u32)?;
            let sseq = self.next_sector_seq;
            self.next_sector_seq = self.next_sector_seq.saturating_add(1);
            Self::write_sector_header(flash, base, sseq)?;
            self.sectors[self.active_count] = Some(FcbSectorMeta {
                sector_idx: next_idx,
                sector_seq: sseq,
                write_cursor: BLOCK_ALIGN as u32,
            });
            self.active_count += 1;
        } else {
            // 全セクタ使用済みのため最古セクタ (sectors[0]) の有効件数を差し引いた上で消去・再利用する
            let oldest = self.sectors[0].ok_or(StorageError::Corrupted)?;
            let dropped =
                self.visit_sector_entries(flash, oldest.sector_idx, &mut |_seq, _bytes| {})?;
            self.valid_entries = self.valid_entries.saturating_sub(dropped);

            let base = (oldest.sector_idx * self.erase_size) as u32;
            flash.erase(base, self.erase_size as u32)?;
            let sseq = self.next_sector_seq;
            self.next_sector_seq = self.next_sector_seq.saturating_add(1);
            Self::write_sector_header(flash, base, sseq)?;

            for i in 0..(self.active_count - 1) {
                self.sectors[i] = self.sectors[i + 1];
            }
            self.sectors[self.active_count - 1] = Some(FcbSectorMeta {
                sector_idx: oldest.sector_idx,
                sector_seq: sseq,
                write_cursor: BLOCK_ALIGN as u32,
            });

            if let Some(latest_off) = self.latest_entry_offset
                && latest_off >= base
                && latest_off < base + self.erase_size as u32
            {
                self.latest_entry_offset = None;
            }
        }
        Ok(())
    }

    fn write_sector_header<F: NorFlash>(
        flash: &mut F,
        base: u32,
        sector_seq: u32,
    ) -> Result<(), StorageError> {
        let mut hdr = [0u8; BLOCK_ALIGN];
        hdr[0..4].copy_from_slice(&FCB_SECTOR_MAGIC.to_le_bytes());
        hdr[4..8].copy_from_slice(&sector_seq.to_le_bytes());
        let crc = crc32_ieee(&hdr[0..12]);
        hdr[12..16].copy_from_slice(&crc.to_le_bytes());
        flash.write(base, &hdr)?;
        Ok(())
    }

    fn read_sector_header<F: NorFlash>(
        flash: &mut F,
        base: u32,
    ) -> Result<Option<u32>, StorageError> {
        let mut hdr = [0u8; BLOCK_ALIGN];
        flash.read(base, &mut hdr)?;
        if is_all_ff(&hdr) {
            return Ok(None);
        }
        let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
        let sseq = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
        let crc = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        if magic != FCB_SECTOR_MAGIC || sseq == 0 || crc32_ieee(&hdr[0..12]) != crc {
            return Ok(None);
        }
        Ok(Some(sseq))
    }

    fn read_entry_at<F: NorFlash>(
        flash: &mut F,
        abs_offset: u32,
    ) -> Result<(u32, usize, [u8; MAX_ENTRY_LEN]), StorageError> {
        let mut hdr = [0u8; BLOCK_ALIGN];
        flash.read(abs_offset, &mut hdr)?;
        let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
        let seq = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
        let len = u16::from_le_bytes([hdr[8], hdr[9]]) as usize;
        let stored_crc = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        if magic != FCB_ENTRY_MAGIC || len > MAX_ENTRY_LEN {
            return Err(StorageError::Corrupted);
        }

        let mut buf = [0u8; MAX_ENTRY_LEN];
        let aligned = align_up_16(len);
        let mut copied = 0usize;
        while copied < aligned {
            let mut blk = [0u8; BLOCK_ALIGN];
            flash.read(abs_offset + (BLOCK_ALIGN + copied) as u32, &mut blk)?;
            let take = (len - copied).min(BLOCK_ALIGN);
            buf[copied..copied + take].copy_from_slice(&blk[..take]);
            copied += BLOCK_ALIGN;
        }

        let mut hasher = Crc32Hasher::new();
        hasher.update(&hdr[0..12]);
        hasher.update(&buf[..len]);
        if hasher.finalize() != stored_crc {
            return Err(StorageError::Corrupted);
        }
        Ok((seq, len, buf))
    }

    fn visit_sector_entries<F, Cb>(
        &self,
        flash: &mut F,
        sector_idx: usize,
        cb: &mut Cb,
    ) -> Result<usize, StorageError>
    where
        F: NorFlash,
        Cb: FnMut(u32, &[u8]),
    {
        let base = (sector_idx * self.erase_size) as u32;
        let mut rel = BLOCK_ALIGN;
        let mut count = 0usize;

        while rel + BLOCK_ALIGN <= self.erase_size {
            let mut hdr = [0u8; BLOCK_ALIGN];
            flash.read(base + rel as u32, &mut hdr)?;
            if is_all_ff(&hdr) {
                rel += BLOCK_ALIGN;
                continue;
            }
            let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
            let len = u16::from_le_bytes([hdr[8], hdr[9]]) as usize;
            let aligned = align_up_16(len);
            if magic != FCB_ENTRY_MAGIC
                || len > MAX_ENTRY_LEN
                || rel + BLOCK_ALIGN + aligned > self.erase_size
            {
                rel += BLOCK_ALIGN;
                continue;
            }
            if let Ok((seq, valid_len, buf)) = Self::read_entry_at(flash, base + rel as u32) {
                cb(seq, &buf[..valid_len]);
                count += 1;
                rel += BLOCK_ALIGN + aligned;
            } else {
                rel += BLOCK_ALIGN;
            }
        }
        Ok(count)
    }

    fn scan_sector<F, Cb>(
        &mut self,
        flash: &mut F,
        sector_idx: usize,
        mut cb: Option<&mut Cb>,
    ) -> Result<u32, StorageError>
    where
        F: NorFlash,
        Cb: FnMut(u32, &[u8]),
    {
        let base = (sector_idx * self.erase_size) as u32;
        let mut rel = BLOCK_ALIGN;
        let mut safe_cursor = BLOCK_ALIGN;

        while rel + BLOCK_ALIGN <= self.erase_size {
            let mut hdr = [0u8; BLOCK_ALIGN];
            flash.read(base + rel as u32, &mut hdr)?;
            if is_all_ff(&hdr) {
                rel += BLOCK_ALIGN;
                continue;
            }
            if rel + BLOCK_ALIGN > safe_cursor {
                safe_cursor = rel + BLOCK_ALIGN;
            }

            let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
            let len = u16::from_le_bytes([hdr[8], hdr[9]]) as usize;
            let aligned = align_up_16(len);
            if magic != FCB_ENTRY_MAGIC
                || len > MAX_ENTRY_LEN
                || rel + BLOCK_ALIGN + aligned > self.erase_size
            {
                rel += BLOCK_ALIGN;
                continue;
            }

            // ペイロード中に非 0xFF があれば破損時でもカーソルをその先へ進める
            for step in (0..aligned).step_by(BLOCK_ALIGN) {
                let mut blk = [0u8; BLOCK_ALIGN];
                flash.read(base + (rel + BLOCK_ALIGN + step) as u32, &mut blk)?;
                if !is_all_ff(&blk) {
                    let end_blk = rel + BLOCK_ALIGN + step + BLOCK_ALIGN;
                    if end_blk > safe_cursor {
                        safe_cursor = end_blk;
                    }
                }
            }

            if let Ok((seq, valid_len, buf)) = Self::read_entry_at(flash, base + rel as u32) {
                if seq >= self.next_entry_seq {
                    self.next_entry_seq = seq.saturating_add(1);
                }
                self.latest_entry_offset = Some(base + rel as u32);
                self.valid_entries += 1;
                if let Some(callback) = cb.as_deref_mut() {
                    callback(seq, &buf[..valid_len]);
                }
                let end_rec = rel + BLOCK_ALIGN + aligned;
                if end_rec > safe_cursor {
                    safe_cursor = end_rec;
                }
                rel = end_rec;
            } else {
                rel += BLOCK_ALIGN;
            }
        }

        Ok(safe_cursor as u32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    /// 実機 ECC 内蔵 Flash (16B 粒度・消去なし二重書き厳禁・1->0 ビット遷移のみ許可) を忠実に再現するシミュレータ。
    struct StrictEccNorFlash {
        mem: Vec<u8>,
        written_blocks: Vec<bool>,
        erase_sz: usize,
        fail_after_writes: Option<usize>,
    }

    impl StrictEccNorFlash {
        fn new(erase_sz: usize, sectors: usize) -> Self {
            let total = erase_sz * sectors;
            Self {
                mem: vec![0xFF; total],
                written_blocks: vec![false; total / BLOCK_ALIGN],
                erase_sz,
                fail_after_writes: None,
            }
        }
    }

    impl NorFlash for StrictEccNorFlash {
        fn erase_size(&self) -> usize {
            self.erase_sz
        }
        fn write_granularity(&self) -> usize {
            BLOCK_ALIGN
        }
        fn capacity(&self) -> usize {
            self.mem.len()
        }
        fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
            let s = offset as usize;
            out.copy_from_slice(&self.mem[s..s + out.len()]);
            Ok(())
        }
        fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
            let s = offset as usize;
            let e = s + len as usize;
            assert_eq!(s % self.erase_sz, 0);
            assert_eq!(e % self.erase_sz, 0);
            self.mem[s..e].fill(0xFF);
            for b in &mut self.written_blocks[(s / BLOCK_ALIGN)..(e / BLOCK_ALIGN)] {
                *b = false;
            }
            Ok(())
        }
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
            let s = offset as usize;
            assert_eq!(s % BLOCK_ALIGN, 0);
            assert_eq!(bytes.len() % BLOCK_ALIGN, 0);

            for (chunk_i, chunk) in bytes.chunks_exact(BLOCK_ALIGN).enumerate() {
                if let Some(rem) = self.fail_after_writes.as_mut() {
                    if *rem == 0 {
                        // 電源断をシミュレート！
                        return Err(HalError::HardwareFault);
                    }
                    *rem -= 1;
                }
                let blk_idx = (s / BLOCK_ALIGN) + chunk_i;
                // STM32U5 128-bit ECC Flash と同様、消去せずに同一 16B ブロックへ 2 回書き込んだら即テスト失敗にする！
                assert!(
                    !self.written_blocks[blk_idx],
                    "double-write without erase detected at 16B block {blk_idx}"
                );
                self.written_blocks[blk_idx] = true;
                let dst = &mut self.mem[blk_idx * BLOCK_ALIGN..(blk_idx + 1) * BLOCK_ALIGN];
                for (d, &src) in dst.iter_mut().zip(chunk) {
                    *d &= src;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn nvs_crud_compaction_and_mid_write_power_loss_recovery() {
        // 1 セクタ = 160B (ヘッダ 16B + 144B データ領域) × 2 セクタのタイトな構成で頻繁な GC を強制発生させる
        let mut flash = StrictEccNorFlash::new(160, 2);
        let mut nvs: NvsStore<32, 8, 4> = NvsStore::mount_or_format(&mut flash).unwrap();

        nvs.set(&mut flash, 0x0001, b"wifi-ssid-alpha").unwrap();
        nvs.set(&mut flash, 0x0002, b"calib=42").unwrap();
        nvs.set(&mut flash, 0x0003, b"temp_tmp").unwrap();
        assert_eq!(nvs.delete(&mut flash, 0x0003).unwrap(), true);

        // キー 0x0001 を 15 回連続上書きし、複数回の自動 GC コンパクションを発動させる
        for iter in 0..15u8 {
            let payload = [b'v', b'=', b'0' + (iter % 10), iter];
            nvs.set(&mut flash, 0x0001, &payload).unwrap();
        }
        assert!(nvs.latest_generation() >= 3);

        // 再マウントして全有効キーが最新値で保持され、削除済みキーが復活していないことを検証
        let mut remounted: NvsStore<32, 8, 4> = NvsStore::mount(&mut flash).unwrap();
        let mut buf = [0u8; 32];
        let len1 = remounted.get(&mut flash, 0x0001, &mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len1], &[b'v', b'=', b'4', 14]);
        let len2 = remounted.get(&mut flash, 0x0002, &mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len2], b"calib=42");
        assert_eq!(remounted.get(&mut flash, 0x0003, &mut buf).unwrap(), None);

        // --- 電源断テスト 1: ペイロード 1 ブロック目だけ書かれてレコードヘッダコミット前に電源断 ---
        flash.fail_after_writes = Some(1);
        assert_eq!(
            remounted.set(&mut flash, 0x0002, b"corrupted-partial-update-24bytes"),
            Err(StorageError::Hal(HalError::HardwareFault))
        );
        flash.fail_after_writes = None;

        // 電源再投入（再マウント）：1 つ前の旧正常値 "calib=42" が無傷で復元され、その後の書き込みも二重書きエラーなく継続できること！
        let mut after_pf1: NvsStore<32, 8, 4> = NvsStore::mount(&mut flash).unwrap();
        let len2_recovered = after_pf1.get(&mut flash, 0x0002, &mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len2_recovered], b"calib=42");
        after_pf1.set(&mut flash, 0x0002, b"calib=99").unwrap();
        let len2_updated = after_pf1.get(&mut flash, 0x0002, &mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len2_updated], b"calib=99");
    }

    #[test]
    fn flash_ring_log_circular_rotation_and_remount_order() {
        // 1 セクタ = 128B (ヘッダ 16B + エントリ [16B+16B=32B] × 3 件) × 3 セクタ
        let mut flash = StrictEccNorFlash::new(128, 3);
        let mut log: FlashRingLog<16, 4> = FlashRingLog::mount_or_format(&mut flash).unwrap();

        // 合計 11 件追記 (3 セクタ定員 9 件を超えるため最古セクタが自動消去・ローテーションされる)
        for seq_i in 1..=11u8 {
            let entry = [0xE0, seq_i];
            let assigned = log.append(&mut flash, &entry).unwrap();
            assert_eq!(assigned, u32::from(seq_i));
        }

        // 再マウント時、最古セクタの 1..=3 が消去され、4..=11 の 8 件が昇順で完全に復元されること
        let mounted: FlashRingLog<16, 4> = FlashRingLog::mount(&mut flash).unwrap();
        assert_eq!(mounted.valid_entry_count(), 8);
        assert_eq!(mounted.latest_sector_sequence(), 4);

        let mut latest = [0u8; 16];
        let (latest_seq, latest_len) = mounted.read_latest(&mut flash, &mut latest).unwrap().unwrap();
        assert_eq!(latest_seq, 11);
        assert_eq!(&latest[..latest_len], &[0xE0, 11]);

        let mut collected = Vec::new();
        mounted
            .for_each_entry(&mut flash, |seq, data| {
                collected.push((seq, data.to_vec()));
            })
            .unwrap();
        assert_eq!(collected.len(), 8);
        assert_eq!(collected[0], (4, vec![0xE0, 4]));
        assert_eq!(collected[7], (11, vec![0xE0, 11]));
    }
}
