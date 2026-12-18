//! `ota`: ファームウェア OTA（Over-The-Air）更新スロット管理・ストリーミング書き込み・
//! Flash リードバック CRC-32 検証・1 回限りテストブートおよび自動ロールバック基盤。
//!
//! - Zephyr `DFU / IMG Manager` + `MCUboot` トレーラ状態機械に相当する機能を、`#![no_std]`・`no-alloc`・`no-panic` で実装。
//! - スロット末尾 64 バイトを 4 つの独立した 16B トレーラブロック（`PendingTestBoot` / `TestBootInProgress` / `Confirmed` / `Rejected`）に分割しているため、
//!   セクタ再消去や同一 16B ブロックへの二重書きを一切行わずに電源断安全な状態遷移が可能（STM32U5 等の 128-bit ECC 内蔵 Flash 完全互換）。
//! - 新ファームウェアのテスト起動後に `confirm_running_image` が呼ばれないままウォッチドッグリセットやクラッシュが発生した場合、
//!   次回起動時の `evaluate_boot_target` が自動的に `Rejected` を記録してプライマリスロットへロールバックし、現場での文鎮化を防止する。

use crate::crc::{Crc32Hasher, crc32_ieee};
use sunshow_hal::{HalError, NorFlash};

const BLOCK_ALIGN: usize = 16;
/// イメージヘッダ固定長（32B = 16B × 2）。
pub const OTA_HEADER_BYTES: usize = 32;
/// スロット末尾トレーラ領域固定長（64B = 16B × 4 状態スロット）。
pub const OTA_TRAILER_BYTES: usize = 64;

const OTA_IMAGE_MAGIC: u32 = 0x534F_5441; // "SOTA"

const TRAILER_MAGIC_PENDING: u32 = 0x4F54_504E; // "OTPN"
const TRAILER_MAGIC_TESTING: u32 = 0x4F54_5453; // "OTTS"
const TRAILER_MAGIC_CONFIRMED: u32 = 0x4F54_4346; // "OTCF"
const TRAILER_MAGIC_REJECTED: u32 = 0x4F54_524A; // "OTRJ"

/// OTA スロット操作およびブート判定エラー。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaError {
    /// 下位 Flash HAL エラー。
    Hal(HalError),
    /// スロット容量・セクタサイズ・書き込み粒度（> 16B）が要件を満たしていない。
    InvalidGeometry,
    /// イメージサイズがスロットの格納可能領域を超えている。
    ImageTooLarge,
    /// ステージング開始宣言のないまま書き込み・完了が呼ばれた。
    NotStaging,
    /// 書き込まれたバイト総数がヘッダ宣言の `payload_size` と一致しない。
    SizeMismatch,
    /// アンチロールバック（ダウングレード防止）検査により旧バージョンが拒否された。
    DowngradeRejected,
    /// イメージヘッダのマジックまたはヘッダ CRC-32 が不正。
    InvalidHeader,
    /// Flash リードバック検証でペイロード CRC-32 不一致を検出した。
    CrcMismatch,
    /// 暗号署名検証フックによりイメージ署名の不正・改ざんが検出された。
    SignatureInvalid,
    /// 現在のトレーラ状態からは要求された状態遷移を行えない。
    InvalidStateTransition,
}

impl From<HalError> for OtaError {
    fn from(e: HalError) -> Self {
        Self::Hal(e)
    }
}

/// ダウングレード防止比較に対応したファームウェアバージョン（`MAJOR.MINOR.PATCH+BUILD`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct OtaVersion {
    pub major: u8,
    pub minor: u8,
    pub patch: u16,
    pub build: u32,
}

impl OtaVersion {
    #[inline]
    pub const fn new(major: u8, minor: u8, patch: u16, build: u32) -> Self {
        Self {
            major,
            minor,
            patch,
            build,
        }
    }
}

/// スロット先頭 32 バイトに配置される自己検証 CRC-32 付き OTA イメージヘッダ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaImageHeader {
    pub version: OtaVersion,
    pub payload_size: u32,
    pub payload_crc32: u32,
    pub flags: u32,
    pub header_crc32: u32,
}

impl OtaImageHeader {
    /// バージョン・ペイロード長・ペイロード CRC-32 から `header_crc32` を自動計算してヘッダを生成する。
    pub const fn new(version: OtaVersion, payload_size: u32, payload_crc32: u32) -> Self {
        Self::with_flags(version, payload_size, payload_crc32, 0)
    }

    /// 拡張フラグ付きでヘッダを生成する。
    pub const fn with_flags(
        version: OtaVersion,
        payload_size: u32,
        payload_crc32: u32,
        flags: u32,
    ) -> Self {
        let mut raw = [0u8; OTA_HEADER_BYTES];
        let m = OTA_IMAGE_MAGIC.to_le_bytes();
        raw[0] = m[0];
        raw[1] = m[1];
        raw[2] = m[2];
        raw[3] = m[3];
        raw[4] = version.major;
        raw[5] = version.minor;
        let p = version.patch.to_le_bytes();
        raw[6] = p[0];
        raw[7] = p[1];
        let b = version.build.to_le_bytes();
        raw[8] = b[0];
        raw[9] = b[1];
        raw[10] = b[2];
        raw[11] = b[3];
        let sz = payload_size.to_le_bytes();
        raw[12] = sz[0];
        raw[13] = sz[1];
        raw[14] = sz[2];
        raw[15] = sz[3];
        let pcrc = payload_crc32.to_le_bytes();
        raw[16] = pcrc[0];
        raw[17] = pcrc[1];
        raw[18] = pcrc[2];
        raw[19] = pcrc[3];
        let fl = flags.to_le_bytes();
        raw[20] = fl[0];
        raw[21] = fl[1];
        raw[22] = fl[2];
        raw[23] = fl[3];

        let mut i = 0;
        let mut body28 = [0u8; 28];
        while i < 28 {
            body28[i] = raw[i];
            i += 1;
        }
        let header_crc32 = crc32_ieee(&body28);

        Self {
            version,
            payload_size,
            payload_crc32,
            flags,
            header_crc32,
        }
    }

    /// 32 バイトのトルエンディアンバイナリ表現へシリアライズする。
    pub fn encode(&self) -> [u8; OTA_HEADER_BYTES] {
        let mut raw = [0u8; OTA_HEADER_BYTES];
        raw[0..4].copy_from_slice(&OTA_IMAGE_MAGIC.to_le_bytes());
        raw[4] = self.version.major;
        raw[5] = self.version.minor;
        raw[6..8].copy_from_slice(&self.version.patch.to_le_bytes());
        raw[8..12].copy_from_slice(&self.version.build.to_le_bytes());
        raw[12..16].copy_from_slice(&self.payload_size.to_le_bytes());
        raw[16..20].copy_from_slice(&self.payload_crc32.to_le_bytes());
        raw[20..24].copy_from_slice(&self.flags.to_le_bytes());
        raw[28..32].copy_from_slice(&self.header_crc32.to_le_bytes());
        raw
    }

    /// 32 バイトの生データからヘッダをデコードし、マジック値と `header_crc32` を検証する。
    pub fn decode(raw: &[u8; OTA_HEADER_BYTES]) -> Result<Self, OtaError> {
        let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if magic != OTA_IMAGE_MAGIC {
            return Err(OtaError::InvalidHeader);
        }
        let stored_hcrc = u32::from_le_bytes([raw[28], raw[29], raw[30], raw[31]]);
        if crc32_ieee(&raw[0..28]) != stored_hcrc {
            return Err(OtaError::InvalidHeader);
        }
        let version = OtaVersion {
            major: raw[4],
            minor: raw[5],
            patch: u16::from_le_bytes([raw[6], raw[7]]),
            build: u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]),
        };
        let payload_size = u32::from_le_bytes([raw[12], raw[13], raw[14], raw[15]]);
        let payload_crc32 = u32::from_le_bytes([raw[16], raw[17], raw[18], raw[19]]);
        let flags = u32::from_le_bytes([raw[20], raw[21], raw[22], raw[23]]);

        Ok(Self {
            version,
            payload_size,
            payload_crc32,
            flags,
            header_crc32: stored_hcrc,
        })
    }
}

/// セカンダリ（更新候補）スロットのライフサイクル状態。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaSlotState {
    /// 未書き込み（白紙）。
    Empty,
    /// 書き込みおよび CRC-32 検証が完了し、次回リセットでの初回テスト起動待ち。
    PendingTestBoot,
    /// ブートローダにより初回テスト起動中（セルフテスト完了の `Confirmed` 記録待ち）。
    TestBootInProgress,
    /// テスト起動後のセルフテストに合格し、恒久有効イメージとして確定済み。
    Confirmed,
    /// 検証失敗・セルフテスト失敗・またはテスト起動中のクラッシュにより拒否・無効化済み。
    Rejected,
}

/// ブートローダがリセット時に下す起動スロット判定結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootDecision {
    /// 通常どおりプライマリスロット（現行安定版）を起動する。
    BootPrimary,
    /// セカンダリスロットの新イメージを **1 回限りのテストモード** で起動する。
    TestBootSecondary(OtaVersion),
    /// セルフテスト確定済みのセカンダリスロットを起動する。
    BootConfirmedSecondary(OtaVersion),
    /// テスト起動中のクラッシュまたは CRC 破損を検知し、セカンダリを拒否してプライマリへ自動ロールバックした。
    RollbackToPrimary,
}

#[inline]
const fn align_up_16(len: usize) -> usize {
    (len + (BLOCK_ALIGN - 1)) & !(BLOCK_ALIGN - 1)
}

#[inline]
fn is_all_ff(bytes: &[u8]) -> bool {
    bytes.iter().all(|&b| b == 0xFF)
}

/// OTA ファームウェアイメージの暗号署名（Ed25519 / ECDSA-P256 / ハードウェア PKA 等）を
/// ヒープ確保なしで物理 Flash リードバックストリーム上から検証するための抽象ポート（DIP）。
pub trait OtaSignatureVerifier {
    /// 検証対象のイメージヘッダを受け取り、ハッシュ・署名検証コンテキストを初期化する。
    fn begin(&mut self, header: &OtaImageHeader);

    /// 物理 Flash から読み戻されたペイロード断片を逐次投入する。
    fn update_payload(&mut self, chunk: &[u8]);

    /// 全ペイロード投入後に `signature` を照合し、正当な署名であれば `true` を返す。
    fn finalize_verify(&mut self, header: &OtaImageHeader, signature: &[u8]) -> bool;
}

/// セカンダリスロットへの任意チャンク長ストリーミング書き込み、オンデマンドセクタ消去、
/// Flash リードバック CRC-32 検証、およびブート状態遷移を担う OTA スロットマネージャ。
pub struct OtaSlotManager {
    expected_header: Option<OtaImageHeader>,
    written_payload: u32,
    flushed_aligned: u32,
    erased_until: u32,
    tail_erased: bool,
    partial_blk: [u8; BLOCK_ALIGN],
    partial_len: usize,
}

impl Default for OtaSlotManager {
    fn default() -> Self {
        Self::new()
    }
}

impl OtaSlotManager {
    pub const fn new() -> Self {
        Self {
            expected_header: None,
            written_payload: 0,
            flushed_aligned: 0,
            erased_until: 0,
            tail_erased: false,
            partial_blk: [0xFF; BLOCK_ALIGN],
            partial_len: 0,
        }
    }

    fn check_slot_geometry<F: NorFlash>(slot: &F) -> Result<(usize, usize), OtaError> {
        let es = slot.erase_size();
        let wg = slot.write_granularity();
        let cap = slot.capacity();
        if es < OTA_HEADER_BYTES + OTA_TRAILER_BYTES
            || !es.is_multiple_of(BLOCK_ALIGN)
            || wg == 0
            || wg > BLOCK_ALIGN
            || !BLOCK_ALIGN.is_multiple_of(wg)
            || cap < es
            || !cap.is_multiple_of(es)
        {
            return Err(OtaError::InvalidGeometry);
        }
        Ok((es, cap))
    }

    /// セカンダリスロットへの新規 OTA イメージステージングを開始する。
    ///
    /// - `min_allowed_version`: `Some(current_ver)` を渡すと、`header.version <= current_ver` の旧版・同一版へのダウングレードを開始前に拒否する。
    /// - 開始時点で先頭セクタ（旧ヘッダ）と末尾セクタ（旧トレーラ）を消去して旧イメージ状態を確実に無効化し、
    ///   ダウンロード途中の電源断で半端なイメージが誤起動することを防止する。
    pub fn begin_staging<F: NorFlash>(
        &mut self,
        secondary: &mut F,
        header: OtaImageHeader,
        min_allowed_version: Option<OtaVersion>,
    ) -> Result<(), OtaError> {
        let (erase_sz, cap) = Self::check_slot_geometry(secondary)?;
        if let Some(min_ver) = min_allowed_version
            && header.version <= min_ver
        {
            return Err(OtaError::DowngradeRejected);
        }

        // ヘッダの自己整合性も事前確認
        let _ = OtaImageHeader::decode(&header.encode())?;

        let aligned_payload = align_up_16(header.payload_size as usize);
        let max_usable = cap.saturating_sub(OTA_HEADER_BYTES + OTA_TRAILER_BYTES);
        if aligned_payload > max_usable {
            return Err(OtaError::ImageTooLarge);
        }

        // 先頭セクタを消去（ヘッダ領域 0..32 は全ペイロード書込完了まで 0xFF のまま保持する）
        secondary.erase(0, erase_sz as u32)?;
        let mut tail_erased = false;
        let last_sector_base = (cap - erase_sz) as u32;
        if last_sector_base > 0 {
            // 末尾トレーラを含む最終セクタも先に消去し、過去の Confirmed 等が残らないことを保証する
            secondary.erase(last_sector_base, erase_sz as u32)?;
            tail_erased = true;
        }

        self.expected_header = Some(header);
        self.written_payload = 0;
        self.flushed_aligned = 0;
        self.erased_until = erase_sz as u32;
        self.tail_erased = tail_erased;
        self.partial_blk = [0xFF; BLOCK_ALIGN];
        self.partial_len = 0;
        Ok(())
    }

    /// 任意のバイト長チャンク（UART / BLE / HTTP / SPI 分割パケット等）をストリーミング追記する。
    /// 内部で 16B 整列ブロックへ束ね、必要なセクタをオンデマンド消去しながら書き込む。
    pub fn write_chunk<F: NorFlash>(
        &mut self,
        secondary: &mut F,
        chunk: &[u8],
    ) -> Result<(), OtaError> {
        let hdr = self.expected_header.ok_or(OtaError::NotStaging)?;
        let chunk_u32 = u32::try_from(chunk.len()).map_err(|_| OtaError::SizeMismatch)?;
        let new_total = self
            .written_payload
            .checked_add(chunk_u32)
            .ok_or(OtaError::SizeMismatch)?;
        if new_total > hdr.payload_size {
            return Err(OtaError::SizeMismatch);
        }

        let (erase_sz, cap) = Self::check_slot_geometry(secondary)?;
        let last_sector_base = (cap - erase_sz) as u32;

        let mut rest = chunk;
        while !rest.is_empty() {
            let space = BLOCK_ALIGN - self.partial_len;
            let take = rest.len().min(space);
            self.partial_blk[self.partial_len..self.partial_len + take]
                .copy_from_slice(&rest[..take]);
            self.partial_len += take;
            rest = &rest[take..];

            if self.partial_len == BLOCK_ALIGN {
                let target_off = OTA_HEADER_BYTES as u32 + self.flushed_aligned;
                self.ensure_erased(
                    secondary,
                    target_off + BLOCK_ALIGN as u32,
                    erase_sz as u32,
                    last_sector_base,
                )?;
                let blk = self.partial_blk;
                secondary.write(target_off, &blk)?;
                self.flushed_aligned += BLOCK_ALIGN as u32;
                self.partial_blk = [0xFF; BLOCK_ALIGN];
                self.partial_len = 0;
            }
        }

        self.written_payload = new_total;
        Ok(())
    }

    /// ステージング書き込みを完了し、**Flash からの実読み出し（Read-back）CRC-32 検証** に合格した場合のみ
    /// 次回起動用の `PendingTestBoot` トレーラをコミットする。
    pub fn finish_and_mark_pending<F: NorFlash>(
        &mut self,
        secondary: &mut F,
    ) -> Result<OtaImageHeader, OtaError> {
        let (erase_sz, cap) = self.flush_staged_payload_and_header(secondary)?;

        // 物理 Flash から全ヘッダ＆全ペイロードをリードバックして CRC-32 を実検証する
        let verified_hdr = Self::verify_slot_image(secondary)?;

        self.commit_pending_trailer(secondary, erase_sz as u32, cap as u32, verified_hdr.payload_crc32)?;
        Ok(verified_hdr)
    }

    /// ステージング書き込みを完了し、**物理 Flash リードバック CRC-32 検証および暗号署名検証（[`OtaSignatureVerifier`]）** の
    /// 両方に合格した場合のみ `PendingTestBoot` トレーラをコミットする。
    ///
    /// 署名不正が検出された場合は `PendingTestBoot` を書き込まず即座にスロットを `Rejected` として封印し、
    /// `Err(OtaError::SignatureInvalid)` を返す。
    pub fn finish_and_mark_pending_signed<F: NorFlash, V: OtaSignatureVerifier>(
        &mut self,
        secondary: &mut F,
        verifier: &mut V,
        signature: &[u8],
    ) -> Result<OtaImageHeader, OtaError> {
        let (erase_sz, cap) = self.flush_staged_payload_and_header(secondary)?;
        if last_sector_needs_erase(cap as u32, erase_sz as u32, self.erased_until, self.tail_erased)
        {
            secondary.erase((cap - erase_sz) as u32, erase_sz as u32)?;
            self.tail_erased = true;
        }

        let verified_hdr = match Self::verify_slot_image_signed(secondary, verifier, signature) {
            Ok(hdr) => hdr,
            Err(e) => {
                if matches!(e, OtaError::SignatureInvalid | OtaError::CrcMismatch) {
                    let _ = Self::reject_if_blank(secondary, cap as u32);
                }
                return Err(e);
            }
        };

        self.commit_pending_trailer(
            secondary,
            erase_sz as u32,
            cap as u32,
            verified_hdr.payload_crc32,
        )?;
        Ok(verified_hdr)
    }

    fn flush_staged_payload_and_header<F: NorFlash>(
        &mut self,
        secondary: &mut F,
    ) -> Result<(usize, usize), OtaError> {
        let hdr = self.expected_header.ok_or(OtaError::NotStaging)?;
        if self.written_payload != hdr.payload_size {
            return Err(OtaError::SizeMismatch);
        }

        let (erase_sz, cap) = Self::check_slot_geometry(secondary)?;
        let last_sector_base = (cap - erase_sz) as u32;

        // 16B 未満の末尾端数が残っていれば 0xFF パディング済み最終ブロックとして書き込む
        if self.partial_len > 0 {
            let target_off = OTA_HEADER_BYTES as u32 + self.flushed_aligned;
            self.ensure_erased(
                secondary,
                target_off + BLOCK_ALIGN as u32,
                erase_sz as u32,
                last_sector_base,
            )?;
            let blk = self.partial_blk;
            secondary.write(target_off, &blk)?;
            self.flushed_aligned += BLOCK_ALIGN as u32;
            self.partial_len = 0;
        }

        // 全ペイロードが Flash 上に揃ってから先頭 32B のイメージヘッダを書き込む
        let raw_hdr = hdr.encode();
        secondary.write(0, &raw_hdr)?;
        self.expected_header = None;
        Ok((erase_sz, cap))
    }

    fn commit_pending_trailer<F: NorFlash>(
        &mut self,
        secondary: &mut F,
        erase_sz: u32,
        cap: u32,
        payload_crc32: u32,
    ) -> Result<(), OtaError> {
        let last_sector_base = cap - erase_sz;
        if last_sector_needs_erase(cap, erase_sz, self.erased_until, self.tail_erased) {
            secondary.erase(last_sector_base, erase_sz)?;
            self.tail_erased = true;
        }
        Self::write_trailer_stage(secondary, cap, 0, TRAILER_MAGIC_PENDING, payload_crc32)
    }

    fn ensure_erased<F: NorFlash>(
        &mut self,
        secondary: &mut F,
        required_end: u32,
        erase_sz: u32,
        last_sector_base: u32,
    ) -> Result<(), OtaError> {
        while self.erased_until < required_end {
            if self.erased_until == last_sector_base && self.tail_erased {
                // begin_staging で既に消去済みの最終セクタは再消去不要
                self.erased_until += erase_sz;
            } else {
                secondary.erase(self.erased_until, erase_sz)?;
                self.erased_until += erase_sz;
            }
        }
        Ok(())
    }

    /// スロット内のイメージヘッダと全ペイロードを 64B 固定スタックチャンクで物理読み出しし、CRC-32 を完全検証する。
    pub fn verify_slot_image<F: NorFlash>(slot: &mut F) -> Result<OtaImageHeader, OtaError> {
        let (_es, cap) = Self::check_slot_geometry(slot)?;
        let mut raw_hdr = [0u8; OTA_HEADER_BYTES];
        slot.read(0, &mut raw_hdr)?;
        let hdr = OtaImageHeader::decode(&raw_hdr)?;

        let max_payload = cap.saturating_sub(OTA_HEADER_BYTES + OTA_TRAILER_BYTES);
        if (hdr.payload_size as usize) > max_payload {
            return Err(OtaError::ImageTooLarge);
        }

        let mut hasher = Crc32Hasher::new();
        let mut remaining = hdr.payload_size as usize;
        let mut offset = OTA_HEADER_BYTES as u32;
        let mut buf = [0u8; 64];

        while remaining > 0 {
            let take = remaining.min(buf.len());
            slot.read(offset, &mut buf[..take])?;
            hasher.update(&buf[..take]);
            offset += take as u32;
            remaining -= take;
        }

        if hasher.finalize() != hdr.payload_crc32 {
            return Err(OtaError::CrcMismatch);
        }
        Ok(hdr)
    }

    /// スロット内のイメージヘッダと全ペイロードを 1 パスで物理リードバックし、
    /// IEEE CRC-32 と [`OtaSignatureVerifier`] による暗号署名の双方を検証する。
    pub fn verify_slot_image_signed<F: NorFlash, V: OtaSignatureVerifier>(
        slot: &mut F,
        verifier: &mut V,
        signature: &[u8],
    ) -> Result<OtaImageHeader, OtaError> {
        let (_es, cap) = Self::check_slot_geometry(slot)?;
        let mut raw_hdr = [0u8; OTA_HEADER_BYTES];
        slot.read(0, &mut raw_hdr)?;
        let hdr = OtaImageHeader::decode(&raw_hdr)?;

        let max_payload = cap.saturating_sub(OTA_HEADER_BYTES + OTA_TRAILER_BYTES);
        if (hdr.payload_size as usize) > max_payload {
            return Err(OtaError::ImageTooLarge);
        }

        verifier.begin(&hdr);
        let mut hasher = Crc32Hasher::new();
        let mut remaining = hdr.payload_size as usize;
        let mut offset = OTA_HEADER_BYTES as u32;
        let mut buf = [0u8; 64];

        while remaining > 0 {
            let take = remaining.min(buf.len());
            slot.read(offset, &mut buf[..take])?;
            hasher.update(&buf[..take]);
            verifier.update_payload(&buf[..take]);
            offset += take as u32;
            remaining -= take;
        }

        if hasher.finalize() != hdr.payload_crc32 {
            return Err(OtaError::CrcMismatch);
        }
        if !verifier.finalize_verify(&hdr, signature) {
            return Err(OtaError::SignatureInvalid);
        }
        Ok(hdr)
    }

    /// スロット末尾の 64B トレーラと先頭ヘッダを読み取り、現在の [`OtaSlotState`] とヘッダ（有効な場合）を返す。
    pub fn inspect_slot<F: NorFlash>(
        slot: &mut F,
    ) -> Result<(OtaSlotState, Option<OtaImageHeader>), OtaError> {
        let (_es, cap) = Self::check_slot_geometry(slot)?;
        let cap_u32 = cap as u32;

        let s1 = Self::read_trailer_stage(slot, cap_u32, 0, TRAILER_MAGIC_PENDING)?;
        let s2 = Self::read_trailer_stage(slot, cap_u32, 1, TRAILER_MAGIC_TESTING)?;
        let s3 = Self::read_trailer_stage(slot, cap_u32, 2, TRAILER_MAGIC_CONFIRMED)?;
        let s4 = Self::read_trailer_stage(slot, cap_u32, 3, TRAILER_MAGIC_REJECTED)?;

        let mut raw_hdr = [0u8; OTA_HEADER_BYTES];
        slot.read(0, &mut raw_hdr)?;
        let maybe_hdr = OtaImageHeader::decode(&raw_hdr).ok();

        let state = match (s1, s2, s3, s4) {
            (_, _, _, StageStatus::Valid(_)) | (_, _, _, StageStatus::DirtyInvalid) => {
                OtaSlotState::Rejected
            }
            (StageStatus::Blank, StageStatus::Blank, StageStatus::Blank, StageStatus::Blank) => {
                OtaSlotState::Empty
            }
            (StageStatus::Valid(_), _, StageStatus::Valid(_), StageStatus::Blank) => {
                OtaSlotState::Confirmed
            }
            (StageStatus::Valid(_), StageStatus::Valid(_), StageStatus::Blank, StageStatus::Blank) => {
                OtaSlotState::TestBootInProgress
            }
            (StageStatus::Valid(_), StageStatus::Blank, StageStatus::Blank, StageStatus::Blank) => {
                OtaSlotState::PendingTestBoot
            }
            _ => OtaSlotState::Rejected,
        };

        Ok((state, maybe_hdr))
    }

    /// ブートローダ起動時のスロット評価・状態遷移を実行する。
    ///
    /// - `PendingTestBoot`: セカンダリの CRC-32 全検証に成功すれば `TestBootInProgress` を記録して `TestBootSecondary`（1 回限りテスト起動）を返す。破損時は `Rejected` を記録して `RollbackToPrimary` を返す。
    /// - `TestBootInProgress`: 前回のテスト起動が `confirm_running_image` に到達せずリセットされた（クラッシュ／WDT 発火）ことを検知し、自動的に `Rejected` を記録して `RollbackToPrimary` を返す。
    /// - `Confirmed`: セカンダリの CRC-32 を検証し、正常なら `BootConfirmedSecondary`（破損なら `RollbackToPrimary`）を返す。
    /// - `Empty` / `Rejected`: 通常どおりプライマリを起動する `BootPrimary` を返す。
    pub fn evaluate_boot_target<F: NorFlash>(secondary: &mut F) -> Result<BootDecision, OtaError> {
        Self::evaluate_boot_target_with_auth(secondary, |_slot, _hdr| true)
    }

    /// セキュアブートローダ向け：CRC-32 検証に加えて任意の署名・真正性検査フック `auth_check` に合格した場合のみ
    /// セカンダリスロットへの遷移（`TestBootSecondary` / `BootConfirmedSecondary`）を許可する。
    /// `auth_check` が `false` を返した場合はセカンダリスロットを `Rejected` として封印し `RollbackToPrimary` を返す。
    pub fn evaluate_boot_target_with_auth<F, Auth>(
        secondary: &mut F,
        mut auth_check: Auth,
    ) -> Result<BootDecision, OtaError>
    where
        F: NorFlash,
        Auth: FnMut(&mut F, &OtaImageHeader) -> bool,
    {
        let (_es, cap) = Self::check_slot_geometry(secondary)?;
        let cap_u32 = cap as u32;
        let (state, _hdr) = Self::inspect_slot(secondary)?;

        match state {
            OtaSlotState::Empty | OtaSlotState::Rejected => Ok(BootDecision::BootPrimary),
            OtaSlotState::PendingTestBoot => match Self::verify_slot_image(secondary) {
                Ok(hdr) if auth_check(secondary, &hdr) => {
                    Self::write_trailer_stage(
                        secondary,
                        cap_u32,
                        1,
                        TRAILER_MAGIC_TESTING,
                        hdr.payload_crc32,
                    )?;
                    Ok(BootDecision::TestBootSecondary(hdr.version))
                }
                _ => {
                    let _ = Self::reject_if_blank(secondary, cap_u32);
                    Ok(BootDecision::RollbackToPrimary)
                }
            },
            OtaSlotState::TestBootInProgress => {
                // テストブート中に確定 (Confirm) されないまま再起動が発生 -> 自動ロールバック発動！
                Self::reject_if_blank(secondary, cap_u32)?;
                Ok(BootDecision::RollbackToPrimary)
            }
            OtaSlotState::Confirmed => match Self::verify_slot_image(secondary) {
                Ok(hdr) if auth_check(secondary, &hdr) => {
                    Ok(BootDecision::BootConfirmedSecondary(hdr.version))
                }
                _ => {
                    let _ = Self::reject_if_blank(secondary, cap_u32);
                    Ok(BootDecision::RollbackToPrimary)
                }
            },
        }
    }

    /// テスト起動中の新ファームウェアが自身のセルフテスト（通信疎通・ペリフェラル初期化等）に合格した際に呼び出し、
    /// セカンダリスロットを `Confirmed`（恒久有効）へ昇格させる。
    pub fn confirm_running_image<F: NorFlash>(secondary: &mut F) -> Result<OtaVersion, OtaError> {
        let (_es, cap) = Self::check_slot_geometry(secondary)?;
        let cap_u32 = cap as u32;
        let (state, _) = Self::inspect_slot(secondary)?;

        match state {
            OtaSlotState::Confirmed => {
                let hdr = Self::verify_slot_image(secondary)?;
                Ok(hdr.version)
            }
            OtaSlotState::TestBootInProgress => {
                let hdr = Self::verify_slot_image(secondary)?;
                Self::write_trailer_stage(
                    secondary,
                    cap_u32,
                    2,
                    TRAILER_MAGIC_CONFIRMED,
                    hdr.payload_crc32,
                )?;
                Ok(hdr.version)
            }
            _ => Err(OtaError::InvalidStateTransition),
        }
    }

    /// セルフテスト失敗時または運用ロールバック要求時に、セカンダリスロットを明示的に `Rejected` へ遷移させる。
    pub fn reject_secondary_image<F: NorFlash>(secondary: &mut F) -> Result<(), OtaError> {
        let (_es, cap) = Self::check_slot_geometry(secondary)?;
        Self::reject_if_blank(secondary, cap as u32)
    }

    fn reject_if_blank<F: NorFlash>(slot: &mut F, cap_u32: u32) -> Result<(), OtaError> {
        if matches!(
            Self::read_trailer_stage(slot, cap_u32, 3, TRAILER_MAGIC_REJECTED)?,
            StageStatus::Blank
        ) {
            Self::write_trailer_stage(slot, cap_u32, 3, TRAILER_MAGIC_REJECTED, 0)?;
        }
        Ok(())
    }

    fn write_trailer_stage<F: NorFlash>(
        slot: &mut F,
        cap_u32: u32,
        stage_index: u32,
        magic: u32,
        tag: u32,
    ) -> Result<(), OtaError> {
        let trailer_base = cap_u32 - OTA_TRAILER_BYTES as u32;
        let off = trailer_base + stage_index * (BLOCK_ALIGN as u32);
        let mut blk = [0u8; BLOCK_ALIGN];
        blk[0..4].copy_from_slice(&magic.to_le_bytes());
        blk[4..8].copy_from_slice(&tag.to_le_bytes());
        blk[8..12].copy_from_slice(&(!magic).to_le_bytes());
        let crc = crc32_ieee(&blk[0..12]);
        blk[12..16].copy_from_slice(&crc.to_le_bytes());
        slot.write(off, &blk)?;
        Ok(())
    }

    fn read_trailer_stage<F: NorFlash>(
        slot: &mut F,
        cap_u32: u32,
        stage_index: u32,
        expected_magic: u32,
    ) -> Result<StageStatus, OtaError> {
        let trailer_base = cap_u32 - OTA_TRAILER_BYTES as u32;
        let off = trailer_base + stage_index * (BLOCK_ALIGN as u32);
        let mut blk = [0u8; BLOCK_ALIGN];
        slot.read(off, &mut blk)?;
        if is_all_ff(&blk) {
            return Ok(StageStatus::Blank);
        }
        let magic = u32::from_le_bytes([blk[0], blk[1], blk[2], blk[3]]);
        let tag = u32::from_le_bytes([blk[4], blk[5], blk[6], blk[7]]);
        let inv = u32::from_le_bytes([blk[8], blk[9], blk[10], blk[11]]);
        let crc = u32::from_le_bytes([blk[12], blk[13], blk[14], blk[15]]);
        if magic == expected_magic && inv == !expected_magic && crc32_ieee(&blk[0..12]) == crc {
            Ok(StageStatus::Valid(tag))
        } else {
            Ok(StageStatus::DirtyInvalid)
        }
    }
}

#[inline]
const fn last_sector_needs_erase(
    cap: u32,
    erase_sz: u32,
    erased_until: u32,
    tail_erased: bool,
) -> bool {
    (cap - erase_sz) >= erased_until && !tail_erased
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StageStatus {
    Blank,
    Valid(u32),
    DirtyInvalid,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    /// 16B ECC 厳密 Flash (消去なし二重書き厳禁) シミュレータ。
    struct EccSlotFlash {
        mem: Vec<u8>,
        written_blocks: Vec<bool>,
        erase_sz: usize,
    }

    impl EccSlotFlash {
        fn new(erase_sz: usize, sectors: usize) -> Self {
            let total = erase_sz * sectors;
            Self {
                mem: vec![0xFF; total],
                written_blocks: vec![false; total / BLOCK_ALIGN],
                erase_sz,
            }
        }
    }

    impl NorFlash for EccSlotFlash {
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
            for (i, chunk) in bytes.chunks_exact(BLOCK_ALIGN).enumerate() {
                let idx = (s / BLOCK_ALIGN) + i;
                assert!(
                    !self.written_blocks[idx],
                    "ECC violation: double write without erase at 16B block {idx}"
                );
                self.written_blocks[idx] = true;
                let dst = &mut self.mem[idx * BLOCK_ALIGN..(idx + 1) * BLOCK_ALIGN];
                for (d, &src) in dst.iter_mut().zip(chunk) {
                    *d &= src;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn ota_streaming_stage_test_boot_and_confirm_lifecycle() {
        // 256B セクタ × 4 = 1024B スロット
        let mut slot = EccSlotFlash::new(256, 4);
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::BootPrimary
        );

        // 非 16B 整列長 (305 バイト) のファームウェアイメージを奇数チャンク (13B ずつ) でストリーミング転送
        let mut fw_image = [0u8; 305];
        for (i, b) in fw_image.iter_mut().enumerate() {
            *b = ((i * 37 + 11) & 0xFF) as u8;
        }
        let running_ver = OtaVersion::new(1, 0, 0, 0);
        let next_ver = OtaVersion::new(1, 1, 0, 0);
        let hdr = OtaImageHeader::new(next_ver, fw_image.len() as u32, crc32_ieee(&fw_image));

        let mut mgr = OtaSlotManager::new();
        // 旧版・同一版へのダウングレードは開始前に拒否されること
        assert_eq!(
            mgr.begin_staging(
                &mut slot,
                OtaImageHeader::new(running_ver, fw_image.len() as u32, hdr.payload_crc32),
                Some(running_ver),
            ),
            Err(OtaError::DowngradeRejected)
        );

        mgr.begin_staging(&mut slot, hdr, Some(running_ver)).unwrap();
        for chunk in fw_image.chunks(13) {
            mgr.write_chunk(&mut slot, chunk).unwrap();
        }
        let verified = mgr.finish_and_mark_pending(&mut slot).unwrap();
        assert_eq!(verified.version, next_ver);
        assert_eq!(
            OtaSlotManager::inspect_slot(&mut slot).unwrap().0,
            OtaSlotState::PendingTestBoot
        );

        // 1 回目のリセット: ブートローダが TestBootSecondary を返し、状態を TestBootInProgress へ遷移させる
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::TestBootSecondary(next_ver)
        );
        assert_eq!(
            OtaSlotManager::inspect_slot(&mut slot).unwrap().0,
            OtaSlotState::TestBootInProgress
        );

        // 新ファームウェアが起動後セルフテストに合格し confirm_running_image を呼ぶ
        assert_eq!(
            OtaSlotManager::confirm_running_image(&mut slot).unwrap(),
            next_ver
        );
        assert_eq!(
            OtaSlotManager::inspect_slot(&mut slot).unwrap().0,
            OtaSlotState::Confirmed
        );

        // 2 回目以降のリセット: 恒久的に BootConfirmedSecondary が選択されること
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::BootConfirmedSecondary(next_ver)
        );
    }

    #[test]
    fn ota_unconfirmed_crash_triggers_automatic_rollback_and_corrupt_flash_rejected() {
        let mut slot = EccSlotFlash::new(256, 4);
        let bad_fw = [0x5Au8; 180];
        let v2 = OtaVersion::new(2, 0, 0, 0);
        let hdr = OtaImageHeader::new(v2, bad_fw.len() as u32, crc32_ieee(&bad_fw));

        let mut mgr = OtaSlotManager::new();
        mgr.begin_staging(&mut slot, hdr, None).unwrap();
        mgr.write_chunk(&mut slot, &bad_fw).unwrap();
        mgr.finish_and_mark_pending(&mut slot).unwrap();

        // 1 回目のリセット: テストブート開始 (PendingTestBoot -> TestBootInProgress)
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::TestBootSecondary(v2)
        );

        // ★ 新ファームウェアが confirm_running_image に到達する前にパニックまたは IWDG リセット発生！
        // 2 回目のリセット: ブートローダが未確定再起動を検知し、自動的に Rejected へ遷移させて RollbackToPrimary を返す！
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::RollbackToPrimary
        );
        assert_eq!(
            OtaSlotManager::inspect_slot(&mut slot).unwrap().0,
            OtaSlotState::Rejected
        );

        // 3 回目以降のリセット: 拒否済みセカンダリは無視され安全に BootPrimary が継続する
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::BootPrimary
        );

        // さらに次の更新 (v2.0.1) でステージング中に Flash ビット反転故障が起きた場合、finish_and_mark_pending のリードバック検証で即検出され Pending にならないこと
        let v201 = OtaVersion::new(2, 0, 1, 0);
        let hdr2 = OtaImageHeader::new(v201, bad_fw.len() as u32, crc32_ieee(&bad_fw));
        mgr.begin_staging(&mut slot, hdr2, Some(v2)).unwrap();
        mgr.write_chunk(&mut slot, &bad_fw).unwrap();
        // Flash ペイロード領域の 1 ビットを破壊
        slot.mem[OTA_HEADER_BYTES + 10] ^= 0x01;
        assert_eq!(
            mgr.finish_and_mark_pending(&mut slot),
            Err(OtaError::CrcMismatch)
        );
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::BootPrimary
        );
    }

    /// テスト用鍵付き MAC 署名検証器のモック（ドメイン非依存の `OtaSignatureVerifier` 実装例）。
    struct KeyedTagVerifier {
        secret_key: u32,
        hasher: Crc32Hasher,
    }

    impl KeyedTagVerifier {
        fn new(secret_key: u32) -> Self {
            Self {
                secret_key,
                hasher: Crc32Hasher::new(),
            }
        }

        fn sign(secret_key: u32, header: &OtaImageHeader, payload: &[u8]) -> [u8; 4] {
            let mut h = Crc32Hasher::new();
            h.update(&secret_key.to_le_bytes());
            h.update(&header.encode());
            h.update(payload);
            h.finalize().to_le_bytes()
        }
    }

    impl OtaSignatureVerifier for KeyedTagVerifier {
        fn begin(&mut self, header: &OtaImageHeader) {
            self.hasher = Crc32Hasher::new();
            self.hasher.update(&self.secret_key.to_le_bytes());
            self.hasher.update(&header.encode());
        }

        fn update_payload(&mut self, chunk: &[u8]) {
            self.hasher.update(chunk);
        }

        fn finalize_verify(&mut self, _header: &OtaImageHeader, signature: &[u8]) -> bool {
            signature == self.hasher.clone().finalize().to_le_bytes()
        }
    }

    #[test]
    fn ota_signed_verification_rejects_forged_signature_and_accepts_authentic_image() {
        let mut slot = EccSlotFlash::new(256, 4);
        let payload = [0x42u8; 200];
        let ver = OtaVersion::new(1, 2, 0, 0);
        let hdr = OtaImageHeader::new(ver, payload.len() as u32, crc32_ieee(&payload));

        let mut verifier = KeyedTagVerifier::new(0xCAFE_BABE);
        let forged_sig = KeyedTagVerifier::sign(0xDEAD_BEEF, &hdr, &payload);

        // 1. 偽造署名イメージは finish_and_mark_pending_signed で拒否され、即 Rejected 封印されること
        let mut mgr = OtaSlotManager::new();
        mgr.begin_staging(&mut slot, hdr, None).unwrap();
        mgr.write_chunk(&mut slot, &payload).unwrap();
        assert_eq!(
            mgr.finish_and_mark_pending_signed(&mut slot, &mut verifier, &forged_sig),
            Err(OtaError::SignatureInvalid)
        );
        assert_eq!(
            OtaSlotManager::inspect_slot(&mut slot).unwrap().0,
            OtaSlotState::Rejected
        );
        assert_eq!(
            OtaSlotManager::evaluate_boot_target(&mut slot).unwrap(),
            BootDecision::BootPrimary
        );

        // 2. 正規署名イメージはリードバック署名検証を通過し、セキュアブート認証フックでも起動許可されること
        let valid_sig = KeyedTagVerifier::sign(0xCAFE_BABE, &hdr, &payload);
        mgr.begin_staging(&mut slot, hdr, None).unwrap();
        for chunk in payload.chunks(19) {
            mgr.write_chunk(&mut slot, chunk).unwrap();
        }
        let verified = mgr
            .finish_and_mark_pending_signed(&mut slot, &mut verifier, &valid_sig)
            .unwrap();
        assert_eq!(verified.version, ver);
        assert_eq!(
            OtaSlotManager::evaluate_boot_target_with_auth(&mut slot, |s, _| {
                OtaSlotManager::verify_slot_image_signed(s, &mut verifier, &valid_sig).is_ok()
            })
            .unwrap(),
            BootDecision::TestBootSecondary(ver)
        );
    }
}
