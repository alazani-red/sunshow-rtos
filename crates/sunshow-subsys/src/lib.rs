#![no_std]
//! `sunshow-subsys`: コンテキスト注入（DI）対応の Interactive Shell、行編集バッファ（`LineEditor`）、
//! 論理タスク Watchdog、ゼロスピン非同期 I/O・共有バス調停、電源断安全 Flash NVS・循環リングログ、
//! CRC-32・OTA ファームウェア更新スロット管理、純粋 AT プロトコルパーサ、および `core::fmt` を引き込まない軽量ロギング・診断基盤。
//!
//! グローバル `static` 変数による裏口結合を避け、明示的なコンテキスト参照（`&mut C`）で
//! 上位ユースケースの Input Port を駆動できるよう設計されている。

#[cfg(test)]
extern crate std;

pub mod at;
pub mod crc;
pub mod diag;
pub mod io;
pub mod ota;
pub mod probe_mailbox;
pub mod storage;
pub mod updi;

pub use crc::{Crc32Hasher, crc8_smbus, crc16_ccitt_false, crc32_ieee};
pub use diag::{
    BootDiagnostics, write_boot_diagnostics, write_kernel_diagnostics, write_reset_reason,
    write_u64_dec,
};
pub use io::{
    AsyncUartPort, InterruptEdgeNotifier, InterruptEdgePin, InterruptUartPipe, SharedI2cBus,
    SharedSpiDevice,
};
pub use ota::{
    BootDecision, OTA_HEADER_BYTES, OTA_TRAILER_BYTES, OtaError, OtaImageHeader,
    OtaSignatureVerifier, OtaSlotManager, OtaSlotState, OtaVersion,
};
pub use storage::{FlashRingLog, NvsStore, StorageError};

use sunshow_hal::{HalError, HardwareWatchdog, SerialPort};
use sunshow_kernel::TaskId;

/// ログ重要度レベル。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum LogLevel {
    Info,
    Warn,
    Error,
}

/// `core::fmt` を一切使わずに 10 進 `u32` をシリアルへ出力する（ROM 数十バイト）。
pub fn write_u32_dec(io: &mut dyn SerialPort, mut value: u32) -> Result<(), HalError> {
    if value == 0 {
        return io.write_bytes(b"0");
    }
    let mut buf = [0u8; 10];
    let mut pos = buf.len();
    while value > 0 {
        pos -= 1;
        buf[pos] = b'0' + (value % 10) as u8;
        value /= 10;
    }
    io.write_bytes(buf.get(pos..).unwrap_or(&[]))
}

/// `core::fmt` を一切使わずに `0x` 付き 8 桁 16 進 `u32` をシリアルへ出力する。
pub fn write_u32_hex(io: &mut dyn SerialPort, value: u32) -> Result<(), HalError> {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut buf = [0u8; 10];
    buf[0] = b'0';
    buf[1] = b'x';
    let mut i = 0;
    while i < 8 {
        let nibble = ((value >> ((7 - i) * 4)) & 0xF) as usize;
        buf[2 + i] = HEX[nibble];
        i += 1;
    }
    io.write_bytes(&buf)
}

/// 軽量構造化 UART ログ出力（`[INF] <tag>: <msg>\r\n`）。
pub fn write_log(
    io: &mut dyn SerialPort,
    level: LogLevel,
    tag: &str,
    msg: &str,
) -> Result<(), HalError> {
    let prefix = match level {
        LogLevel::Info => b"[INF] ",
        LogLevel::Warn => b"[WRN] ",
        LogLevel::Error => b"[ERR] ",
    };
    io.write_bytes(prefix)?;
    io.write_bytes(tag.as_bytes())?;
    io.write_bytes(b": ")?;
    io.write_bytes(msg.as_bytes())?;
    io.write_bytes(b"\r\n")
}

/// 論理タスク Watchdog：各重要タスクのハートビート（生存報告）を監視し、
/// ハング（固まり・デッドロック）したタスクを特定する。
pub struct TaskWatchdog<const MAX_WATCHED: usize> {
    entries: [Option<WatchEntry>; MAX_WATCHED],
}

#[derive(Debug, Clone, Copy)]
struct WatchEntry {
    task_id: TaskId,
    timeout_ticks: u64,
    last_feed_tick: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchdogError {
    TableFull,
    TaskNotRegistered,
}

impl<const MAX_WATCHED: usize> Default for TaskWatchdog<MAX_WATCHED> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_WATCHED: usize> TaskWatchdog<MAX_WATCHED> {
    pub const fn new() -> Self {
        Self {
            entries: [None; MAX_WATCHED],
        }
    }

    pub fn register(
        &mut self,
        task_id: TaskId,
        timeout_ticks: u64,
        now_tick: u64,
    ) -> Result<(), WatchdogError> {
        for slot in &mut self.entries {
            if slot.is_none() {
                *slot = Some(WatchEntry {
                    task_id,
                    timeout_ticks,
                    last_feed_tick: now_tick,
                });
                return Ok(());
            }
        }
        Err(WatchdogError::TableFull)
    }

    pub fn feed(&mut self, task_id: TaskId, now_tick: u64) -> Result<(), WatchdogError> {
        for slot in &mut self.entries {
            if let Some(entry) = slot
                && entry.task_id == task_id
            {
                entry.last_feed_tick = now_tick;
                return Ok(());
            }
        }
        Err(WatchdogError::TaskNotRegistered)
    }

    pub fn check_expired(&self, now_tick: u64) -> Option<TaskId> {
        for entry in self.entries.iter().flatten() {
            if now_tick.saturating_sub(entry.last_feed_tick) > entry.timeout_ticks {
                return Some(entry.task_id);
            }
        }
        None
    }

    /// 論理 [`TaskWatchdog`] と物理 [`HardwareWatchdog`]（IWDG 等）の階層連動監視：
    /// 全監視対象タスクが期限内に生存報告している場合のみ物理ハードウェアウォッチドッグを `feed()` し、
    /// ハングタスクが存在する場合は物理フィードを即座に抑止して `Err(hung_task_id)` を返す。
    pub fn supervise_with_hw<W: HardwareWatchdog>(
        &self,
        now_tick: u64,
        hw_wdt: &mut W,
    ) -> Result<(), TaskId> {
        if let Some(hung_id) = self.check_expired(now_tick) {
            Err(hung_id)
        } else {
            hw_wdt.feed();
            Ok(())
        }
    }
}

const BS_CHUNK: &[u8; 16] = &[b'\x08'; 16];
const SP_CHUNK: &[u8; 16] = &[b' '; 16];

fn write_repeated_chunk(
    io: &mut dyn SerialPort,
    chunk: &[u8; 16],
    mut count: usize,
) -> Result<(), HalError> {
    while count > 0 {
        let step = if count > chunk.len() {
            chunk.len()
        } else {
            count
        };
        if let Some(sub) = chunk.get(..step) {
            io.write_bytes(sub)?;
        }
        count -= step;
    }
    Ok(())
}

fn copy_slice_bounded(dst: &mut [u8], src: &[u8]) -> usize {
    let n = if dst.len() < src.len() {
        dst.len()
    } else {
        src.len()
    };
    let mut i = 0;
    while i < n {
        if let (Some(d), Some(&s)) = (dst.get_mut(i), src.get(i)) {
            *d = s;
        }
        i += 1;
    }
    n
}

fn bytes_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a.get(i) != b.get(i) {
            return false;
        }
        i += 1;
    }
    true
}

fn has_non_whitespace(bytes: &[u8]) -> bool {
    let mut i = 0;
    while i < bytes.len() {
        if let Some(&b) = bytes.get(i)
            && !b.is_ascii_whitespace()
        {
            return true;
        }
        i += 1;
    }
    false
}

/// 行編集アクション種別（CSI / SS3 / Ctrl ショートカットの共通ディスパッチ先）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EditKey {
    Up,
    Down,
    Right,
    Left,
    Home,
    End,
    Delete,
}

/// ANSI / VT100 エスケープシーケンスの受信状態機械。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EscapeState {
    Normal,
    /// `ESC` (`0x1B`) 受信直後。
    Esc,
    /// `ESC [` (CSI) パラメータ読み取り中。
    Csi {
        param: u8,
        has_param: bool,
        complex: bool,
    },
    /// `ESC O` (SS3: Application Cursor Keys) 受信直後。
    Ss3,
}

/// シリアル端末向けのゼロアロケーション行編集器（コマンド履歴追跡・左右カーソル移動・途中編集対応）。
/// - `CR` (`\r`), `LF` (`\n`), `CRLF` (`\r\n`) のいずれの改行設定でもプロンプト二重出力を防止
/// - ポート接続瞬間の制御ノイズ（`0x00` 等）を無視し、印字可能 ASCII (`0x20..=0x7E`) のみを受理
/// - ANSI / VT100 矢印キー（`ESC [ A..D` / `ESC O A..D`）および `Ctrl+P/N/B/F/A/E` による
///   上下コマンド履歴追跡（入力途中下書きの自動退避・連続重複除外付き）と左右カーソル移動に対応
/// - カーソル位置での途中文字挿入、`Backspace` / `DEL` (`0x08` / `0x7F`)、`Delete` (`ESC [ 3 ~`)、
///   `Home` / `End`、および `Ctrl+C` (`0x03`) 行キャンセルに対応
/// - 非同期ログ割り込み表示後にプロンプト・入力途中の文字列・カーソル位置を復元可能
pub struct LineEditor<const MAX_LINE: usize = 64, const HISTORY_DEPTH: usize = 8> {
    buf: [u8; MAX_LINE],
    len: usize,
    cursor: usize,
    last_was_cr: bool,
    escape_state: EscapeState,
    history: [[u8; MAX_LINE]; HISTORY_DEPTH],
    history_lens: [usize; HISTORY_DEPTH],
    history_head: usize,
    history_count: usize,
    browse_offset: usize,
    draft_buf: [u8; MAX_LINE],
    draft_len: usize,
}

/// `LineEditor::feed_byte` の状態遷移結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineEditOutcome {
    /// 行継続中（または無視・処理済みの制御シーケンス）。
    Pending,
    /// 空行で改行または `Ctrl+C` によりプロンプトのみ再表示済み。
    EmptyPrompted,
    /// 長さ `usize` バイトのコマンド行が確定した（`take_submitted` で取得後、`print_prompt` を呼ぶ）。
    Submitted(usize),
}

impl<const MAX_LINE: usize, const HISTORY_DEPTH: usize> Default
    for LineEditor<MAX_LINE, HISTORY_DEPTH>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_LINE: usize, const HISTORY_DEPTH: usize> LineEditor<MAX_LINE, HISTORY_DEPTH> {
    pub const PROMPT: &'static [u8] = b"sunshow> ";

    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_LINE],
            len: 0,
            cursor: 0,
            last_was_cr: false,
            escape_state: EscapeState::Normal,
            history: [[0; MAX_LINE]; HISTORY_DEPTH],
            history_lens: [0; HISTORY_DEPTH],
            history_head: 0,
            history_count: 0,
            browse_offset: 0,
            draft_buf: [0; MAX_LINE],
            draft_len: 0,
        }
    }

    /// 現在保持されているコマンド履歴の件数を返す。
    #[inline]
    pub const fn history_len(&self) -> usize {
        self.history_count
    }

    /// 現在のカーソル位置（バイトオフセット `0..=len`）を返す。
    #[inline]
    pub const fn cursor_pos(&self) -> usize {
        self.cursor
    }

    /// プロンプト（`sunshow> `）のみを出力する。
    pub fn print_prompt(&self, io: &mut dyn SerialPort) -> Result<(), HalError> {
        io.write_bytes(Self::PROMPT)
    }

    /// 非同期イベントログを出力した後にプロンプト・入力中文字列・カーソル位置を再描画する。
    pub fn reprint_prompt_and_input(&self, io: &mut dyn SerialPort) -> Result<(), HalError> {
        io.write_bytes(Self::PROMPT)?;
        if let Some(active) = self.buf.get(..self.len)
            && !active.is_empty()
        {
            io.write_bytes(active)?;
            write_repeated_chunk(io, BS_CHUNK, self.len.saturating_sub(self.cursor))?;
        }
        Ok(())
    }

    /// `LineEditOutcome::Submitted(len)` 確定時に内部バッファ上の `&str` を参照取得し、編集長をリセットする。
    pub fn take_submitted(&mut self, submitted_len: usize) -> Option<&str> {
        self.len = 0;
        self.cursor = 0;
        let raw = self.buf.get(..submitted_len)?;
        core::str::from_utf8(raw).ok()
    }

    /// 1 バイトを入力してエコー制御・カーソル編集・履歴追跡および行確定判定を行う。
    pub fn feed_byte(
        &mut self,
        byte: u8,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.escape_state != EscapeState::Normal {
            if byte == 0x1B {
                self.last_was_cr = false;
                self.escape_state = EscapeState::Esc;
                return Ok(LineEditOutcome::Pending);
            }
            if byte < 0x20 || byte == 0x7F {
                // 不完全なエスケープ中に改行や Ctrl+C 等の制御文字が到着した場合はシーケンスを破棄して通常処理へ回す
                self.escape_state = EscapeState::Normal;
            } else {
                self.last_was_cr = false;
                return self.feed_escape_byte(byte, echo, io);
            }
        }

        match byte {
            b'\r' => {
                self.last_was_cr = true;
                self.finish_line(echo, io)
            }
            b'\n' => {
                if self.last_was_cr {
                    // 直前の `\r` で既に改行処理済みのため、`CRLF` の `\n` を読み飛ばす
                    self.last_was_cr = false;
                    return Ok(LineEditOutcome::Pending);
                }
                self.finish_line(echo, io)
            }
            0x1B => {
                self.last_was_cr = false;
                self.escape_state = EscapeState::Esc;
                Ok(LineEditOutcome::Pending)
            }
            0x03 => {
                // Ctrl+C: 現在の入力行・履歴参照状態を破棄して新しいプロンプトを出す
                self.last_was_cr = false;
                self.len = 0;
                self.cursor = 0;
                self.browse_offset = 0;
                self.draft_len = 0;
                if echo {
                    io.write_bytes(b"^C\r\n")?;
                    self.print_prompt(io)?;
                }
                Ok(LineEditOutcome::EmptyPrompted)
            }
            0x01 => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::Home, echo, io)
            }
            0x05 => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::End, echo, io)
            }
            0x02 => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::Left, echo, io)
            }
            0x06 => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::Right, echo, io)
            }
            0x10 => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::Up, echo, io)
            }
            0x0E => {
                self.last_was_cr = false;
                self.apply_edit_key(EditKey::Down, echo, io)
            }
            0x08 | 0x7F => {
                self.last_was_cr = false;
                self.backspace_before_cursor(echo, io)
            }
            0x20..=0x7E => {
                self.last_was_cr = false;
                self.insert_printable(byte, echo, io)
            }
            _ => {
                // その他の非印字制御文字（0x00 ブレークノイズ等）は安全に無視する
                self.last_was_cr = false;
                Ok(LineEditOutcome::Pending)
            }
        }
    }

    fn apply_edit_key(
        &mut self,
        key: EditKey,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        match key {
            EditKey::Up => self.history_up(echo, io),
            EditKey::Down => self.history_down(echo, io),
            EditKey::Right => self.move_cursor_right(echo, io),
            EditKey::Left => self.move_cursor_left(echo, io),
            EditKey::Home => self.move_cursor_home(echo, io),
            EditKey::End => self.move_cursor_end(echo, io),
            EditKey::Delete => self.delete_at_cursor(echo, io),
        }
    }

    fn feed_escape_byte(
        &mut self,
        byte: u8,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        let mapped_key = match self.escape_state {
            EscapeState::Normal => None,
            EscapeState::Esc => match byte {
                b'[' => {
                    self.escape_state = EscapeState::Csi {
                        param: 0,
                        has_param: false,
                        complex: false,
                    };
                    None
                }
                b'O' => {
                    self.escape_state = EscapeState::Ss3;
                    None
                }
                _ => {
                    self.escape_state = EscapeState::Normal;
                    None
                }
            },
            EscapeState::Ss3 => {
                self.escape_state = EscapeState::Normal;
                Self::map_letter_key(byte)
            }
            EscapeState::Csi {
                param,
                has_param,
                complex,
            } => match byte {
                b'0'..=b'9' => {
                    let next_param = param.saturating_mul(10).saturating_add(byte - b'0');
                    self.escape_state = EscapeState::Csi {
                        param: next_param,
                        has_param: true,
                        complex,
                    };
                    None
                }
                0x20..=0x3F => {
                    self.escape_state = EscapeState::Csi {
                        param,
                        has_param,
                        complex: true,
                    };
                    None
                }
                _ => {
                    // 0x40..=0x7E: CSI 終端バイト
                    self.escape_state = EscapeState::Normal;
                    if complex {
                        None
                    } else if byte == b'~' && has_param {
                        match param {
                            1 | 7 => Some(EditKey::Home),
                            3 => Some(EditKey::Delete),
                            4 | 8 => Some(EditKey::End),
                            _ => None,
                        }
                    } else if !has_param || param == 1 {
                        Self::map_letter_key(byte)
                    } else {
                        None
                    }
                }
            },
        };

        if let Some(key) = mapped_key {
            self.apply_edit_key(key, echo, io)
        } else {
            Ok(LineEditOutcome::Pending)
        }
    }

    const fn map_letter_key(byte: u8) -> Option<EditKey> {
        match byte {
            b'A' => Some(EditKey::Up),
            b'B' => Some(EditKey::Down),
            b'C' => Some(EditKey::Right),
            b'D' => Some(EditKey::Left),
            b'H' => Some(EditKey::Home),
            b'F' => Some(EditKey::End),
            _ => None,
        }
    }

    fn insert_printable(
        &mut self,
        byte: u8,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.len >= MAX_LINE {
            return Ok(LineEditOutcome::Pending);
        }
        let mut i = self.len;
        while i > self.cursor {
            if let Some(prev) = self.buf.get(i - 1).copied()
                && let Some(dst) = self.buf.get_mut(i)
            {
                *dst = prev;
            }
            i -= 1;
        }
        let insert_pos = self.cursor;
        if let Some(slot) = self.buf.get_mut(insert_pos) {
            *slot = byte;
        }
        self.len += 1;
        self.cursor += 1;
        if echo {
            if let Some(tail) = self.buf.get(insert_pos..self.len) {
                io.write_bytes(tail)?;
            }
            write_repeated_chunk(io, BS_CHUNK, self.len.saturating_sub(self.cursor))?;
        }
        Ok(LineEditOutcome::Pending)
    }

    fn backspace_before_cursor(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor == 0 || self.len == 0 {
            return Ok(LineEditOutcome::Pending);
        }
        self.cursor -= 1;
        if echo {
            io.write_bytes(b"\x08")?;
        }
        self.delete_at_cursor(echo, io)
    }

    fn delete_at_cursor(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor >= self.len {
            return Ok(LineEditOutcome::Pending);
        }
        let mut i = self.cursor;
        while i + 1 < self.len {
            if let Some(next) = self.buf.get(i + 1).copied()
                && let Some(dst) = self.buf.get_mut(i)
            {
                *dst = next;
            }
            i += 1;
        }
        self.len -= 1;
        if echo {
            if let Some(tail) = self.buf.get(self.cursor..self.len)
                && !tail.is_empty()
            {
                io.write_bytes(tail)?;
            }
            io.write_bytes(b" ")?;
            write_repeated_chunk(io, BS_CHUNK, (self.len + 1).saturating_sub(self.cursor))?;
        }
        Ok(LineEditOutcome::Pending)
    }

    fn move_cursor_left(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor > 0 {
            self.cursor -= 1;
            if echo {
                io.write_bytes(b"\x08")?;
            }
        }
        Ok(LineEditOutcome::Pending)
    }

    fn move_cursor_right(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor < self.len {
            if echo
                && let Some(&ch) = self.buf.get(self.cursor)
            {
                io.write_bytes(&[ch])?;
            }
            self.cursor += 1;
        }
        Ok(LineEditOutcome::Pending)
    }

    fn move_cursor_home(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor > 0 {
            let move_back = self.cursor;
            self.cursor = 0;
            if echo {
                write_repeated_chunk(io, BS_CHUNK, move_back)?;
            }
        }
        Ok(LineEditOutcome::Pending)
    }

    fn move_cursor_end(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.cursor < self.len {
            if echo
                && let Some(rest) = self.buf.get(self.cursor..self.len)
                && !rest.is_empty()
            {
                io.write_bytes(rest)?;
            }
            self.cursor = self.len;
        }
        Ok(LineEditOutcome::Pending)
    }

    /// `offset` 個前（`1 <= offset <= self.history_count`）の履歴スロット添字を返す（除算命令不使用）。
    fn history_slot_index(&self, offset: usize) -> Option<usize> {
        if HISTORY_DEPTH == 0 || offset == 0 || offset > self.history_count {
            return None;
        }
        if self.history_head >= offset {
            Some(self.history_head - offset)
        } else {
            Some(self.history_head + HISTORY_DEPTH - offset)
        }
    }

    fn push_history(&mut self, len: usize) {
        if HISTORY_DEPTH == 0 || len == 0 {
            return;
        }
        let Some(candidate) = self.buf.get(..len) else {
            return;
        };
        if !has_non_whitespace(candidate) {
            return;
        }
        if let Some(latest_idx) = self.history_slot_index(1)
            && let Some(&latest_len) = self.history_lens.get(latest_idx)
            && let Some(latest_entry) = self.history.get(latest_idx)
            && let Some(latest_bytes) = latest_entry.get(..latest_len)
            && bytes_eq(latest_bytes, candidate)
        {
            return;
        }

        let slot_idx = self.history_head;
        if let Some(slot) = self.history.get_mut(slot_idx) {
            let copied = copy_slice_bounded(slot, candidate);
            if let Some(len_slot) = self.history_lens.get_mut(slot_idx) {
                *len_slot = copied;
            }
        }
        self.history_head = if self.history_head + 1 >= HISTORY_DEPTH {
            0
        } else {
            self.history_head + 1
        };
        if self.history_count < HISTORY_DEPTH {
            self.history_count += 1;
        }
    }

    fn replace_line_from_history_or_draft(
        &mut self,
        target_offset: usize,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        let old_len = self.len;
        let old_cursor = self.cursor;

        let new_len = if target_offset == 0 {
            let n = if self.draft_len <= MAX_LINE {
                self.draft_len
            } else {
                MAX_LINE
            };
            if let Some(src) = self.draft_buf.get(..n) {
                copy_slice_bounded(&mut self.buf, src)
            } else {
                0
            }
        } else {
            let Some(idx) = self.history_slot_index(target_offset) else {
                return Ok(());
            };
            let hist_len = self.history_lens.get(idx).copied().unwrap_or(0);
            let n = if hist_len <= MAX_LINE {
                hist_len
            } else {
                MAX_LINE
            };
            if let Some(entry) = self.history.get(idx)
                && let Some(src) = entry.get(..n)
            {
                copy_slice_bounded(&mut self.buf, src)
            } else {
                0
            }
        };

        self.len = new_len;
        self.cursor = new_len;
        self.browse_offset = target_offset;

        if echo {
            write_repeated_chunk(io, BS_CHUNK, old_cursor)?;
            if let Some(active) = self.buf.get(..new_len)
                && !active.is_empty()
            {
                io.write_bytes(active)?;
            }
            if old_len > new_len {
                let diff = old_len - new_len;
                write_repeated_chunk(io, SP_CHUNK, diff)?;
                write_repeated_chunk(io, BS_CHUNK, diff)?;
            }
        }
        Ok(())
    }

    fn history_up(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if HISTORY_DEPTH == 0 || self.browse_offset >= self.history_count {
            return Ok(LineEditOutcome::Pending);
        }
        if self.browse_offset == 0 {
            if let Some(cur) = self.buf.get(..self.len) {
                self.draft_len = copy_slice_bounded(&mut self.draft_buf, cur);
            } else {
                self.draft_len = 0;
            }
        }
        let next_offset = self.browse_offset + 1;
        self.replace_line_from_history_or_draft(next_offset, echo, io)?;
        Ok(LineEditOutcome::Pending)
    }

    fn history_down(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if self.browse_offset == 0 {
            return Ok(LineEditOutcome::Pending);
        }
        let next_offset = self.browse_offset - 1;
        self.replace_line_from_history_or_draft(next_offset, echo, io)?;
        Ok(LineEditOutcome::Pending)
    }

    fn finish_line(
        &mut self,
        echo: bool,
        io: &mut dyn SerialPort,
    ) -> Result<LineEditOutcome, HalError> {
        if echo {
            io.write_bytes(b"\r\n")?;
        }
        self.browse_offset = 0;
        self.draft_len = 0;
        if self.len > 0 {
            let submitted = self.len;
            self.push_history(submitted);
            self.len = 0;
            self.cursor = 0;
            Ok(LineEditOutcome::Submitted(submitted))
        } else {
            self.cursor = 0;
            if echo {
                self.print_prompt(io)?;
            }
            Ok(LineEditOutcome::EmptyPrompted)
        }
    }
}

/// コンテキスト注入（DI）対応の Interactive Shell コマンドハンドラ型（`no-alloc`・グローバル状態不要）。
pub type ShellHandler<C = ()> =
    fn(ctx: &mut C, args: &[&str], io: &mut dyn SerialPort) -> Result<(), HalError>;

/// コンテキスト型 `C` に対するシェルコマンド定義。
pub struct ShellCommand<C = ()> {
    pub name: &'static str,
    pub summary: &'static str,
    pub handler: ShellHandler<C>,
}

impl<C> Copy for ShellCommand<C> {}
impl<C> Clone for ShellCommand<C> {
    fn clone(&self) -> Self {
        *self
    }
}

/// ヒープおよびグローバル変数を使わない依存注入対応の軽量対話シェル。
pub struct InteractiveShell<
    'a,
    C = (),
    const MAX_LINE: usize = 64,
    const MAX_ARGS: usize = 6,
    const HISTORY_DEPTH: usize = 8,
> {
    commands: &'a [ShellCommand<C>],
    editor: LineEditor<MAX_LINE, HISTORY_DEPTH>,
    echo: bool,
}

impl<'a, C, const MAX_LINE: usize, const MAX_ARGS: usize, const HISTORY_DEPTH: usize>
    InteractiveShell<'a, C, MAX_LINE, MAX_ARGS, HISTORY_DEPTH>
{
    pub const fn new(commands: &'a [ShellCommand<C>]) -> Self {
        Self {
            commands,
            editor: LineEditor::new(),
            echo: false,
        }
    }

    /// 実機ターミナル向けにエコーバック＆プロンプト（`sunshow> `）を有効化したインスタンスを生成する。
    pub const fn with_echo(commands: &'a [ShellCommand<C>]) -> Self {
        Self {
            commands,
            editor: LineEditor::new(),
            echo: true,
        }
    }

    /// 内部の [`LineEditor`] への参照を返す。
    #[inline]
    pub const fn editor(&self) -> &LineEditor<MAX_LINE, HISTORY_DEPTH> {
        &self.editor
    }

    /// プロンプト文字列を出力する。
    pub fn print_prompt(&self, io: &mut dyn SerialPort) -> Result<(), HalError> {
        self.editor.print_prompt(io)
    }

    /// 非同期ログ割り込み表示後にプロンプト・入力中文字列・カーソル位置を復元する。
    pub fn reprint_prompt_and_input(&self, io: &mut dyn SerialPort) -> Result<(), HalError> {
        self.editor.reprint_prompt_and_input(io)
    }

    fn dispatch_commands(
        commands: &[ShellCommand<C>],
        ctx: &mut C,
        line: &str,
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        dispatch_shell_line::<C, MAX_ARGS>(commands, ctx, line, io)
    }

    /// 注入されたコンテキスト `ctx` に対して 1 行のコマンドを実行する。
    pub fn execute_line(
        &self,
        ctx: &mut C,
        line: &str,
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        Self::dispatch_commands(self.commands, ctx, line, io)
    }

    /// 受信バイトを1文字ずつ供給し、改行到達時にコンテキスト `ctx` へコマンドをディスパッチする。
    pub fn poll_byte(
        &mut self,
        ctx: &mut C,
        byte: u8,
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        if let LineEditOutcome::Submitted(len) = self.editor.feed_byte(byte, self.echo, io)? {
            if let Some(line_str) = self.editor.take_submitted(len) {
                Self::dispatch_commands(self.commands, ctx, line_str, io)?;
            }
            if self.echo {
                self.editor.print_prompt(io)?;
            }
        }
        Ok(())
    }
}

/// 編集バッファ（[`LineEditor`]）をスタック上に一切確保せず、確定済みの 1 行コマンド文字列を
/// 直接コマンドテーブルへディスパッチするゼロバッファ関数。
///
/// タスク側で既に独立した [`LineEditor`] を保持している場合に、重複バッファ確保によるスタック消費を防ぐ。
pub fn dispatch_shell_line<C, const MAX_ARGS: usize>(
    commands: &[ShellCommand<C>],
    ctx: &mut C,
    line: &str,
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return Ok(());
    }

    if str_eq(trimmed, "help") {
        io.write_bytes(b"Available commands:\r\n")?;
        for cmd in commands {
            io.write_bytes(b"  ")?;
            io.write_bytes(cmd.name.as_bytes())?;
            io.write_bytes(b" - ")?;
            io.write_bytes(cmd.summary.as_bytes())?;
            io.write_bytes(b"\r\n")?;
        }
        return Ok(());
    }

    let mut args: [&str; MAX_ARGS] = [""; MAX_ARGS];
    let mut count = 0usize;
    for token in trimmed.split_ascii_whitespace() {
        if let Some(slot) = args.get_mut(count) {
            *slot = token;
            count += 1;
        } else {
            break;
        }
    }

    let Some(&cmd_name) = args.first() else {
        return Ok(());
    };
    let cmd_args = args.get(1..count).unwrap_or(&[]);

    for cmd in commands {
        if str_eq(cmd.name, cmd_name) {
            return (cmd.handler)(ctx, cmd_args, io);
        }
    }

    io.write_bytes(b"Unknown command: ")?;
    io.write_bytes(cmd_name.as_bytes())?;
    io.write_bytes(b"\r\n")
}

#[inline(never)]
pub fn str_eq(a: &str, b: &str) -> bool {
    let ab = a.as_bytes();
    let bb = b.as_bytes();
    if ab.len() != bb.len() {
        return false;
    }
    let mut i = 0;
    while i < ab.len() {
        if core::hint::black_box(ab[i]) != core::hint::black_box(bb[i]) {
            return false;
        }
        i += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    struct MockSerial {
        out: Vec<u8>,
    }

    impl SerialPort for MockSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            self.out.extend_from_slice(bytes);
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    struct CounterCtx {
        pings: u32,
    }

    fn cmd_ping(ctx: &mut CounterCtx, _args: &[&str], io: &mut dyn SerialPort) -> Result<(), HalError> {
        ctx.pings += 1;
        io.write_bytes(b"pong\r\n")
    }

    #[test]
    fn context_injected_shell_dispatches_without_globals() {
        const CMDS: &[ShellCommand<CounterCtx>] = &[ShellCommand {
            name: "ping",
            summary: "Respond with pong and increment injected context",
            handler: cmd_ping,
        }];
        let mut shell: InteractiveShell<'_, CounterCtx, 64, 8> = InteractiveShell::with_echo(CMDS);
        let mut serial = MockSerial { out: Vec::new() };
        let mut ctx = CounterCtx { pings: 0 };

        // 先頭ノイズ (0x00) の無視、バックスペース編集、CRLF での単一プロンプト出力を検証
        for &b in b"\x00pinX\x08g\r\n" {
            shell.poll_byte(&mut ctx, b, &mut serial).unwrap();
        }
        assert_eq!(&serial.out, b"pinX\x08 \x08g\r\npong\r\nsunshow> ");
        assert_eq!(ctx.pings, 1);
    }

    /// 1 行シリアル端末の表示画面とカーソル位置を模擬してエコー出力の視覚的整合性を検証するテスト補助器。
    struct VirtualTermLine {
        cells: Vec<u8>,
        col: usize,
    }

    impl VirtualTermLine {
        fn new() -> Self {
            Self {
                cells: Vec::new(),
                col: 0,
            }
        }

        fn feed_output(&mut self, bytes: &[u8]) {
            for &b in bytes {
                match b {
                    b'\r' => self.col = 0,
                    b'\n' => {
                        self.cells.clear();
                        self.col = 0;
                    }
                    0x08 => {
                        self.col = self.col.saturating_sub(1);
                    }
                    0x20..=0x7E => {
                        if self.col >= self.cells.len() {
                            self.cells.resize(self.col + 1, b' ');
                        }
                        self.cells[self.col] = b;
                        self.col += 1;
                    }
                    _ => {}
                }
            }
        }

        fn visible_trimmed(&self) -> &str {
            let end = self
                .cells
                .iter()
                .rposition(|&c| c != b' ')
                .map(|idx| idx + 1)
                .unwrap_or(0);
            core::str::from_utf8(&self.cells[..end]).unwrap()
        }
    }

    fn feed_all_and_collect<const MAX_LINE: usize, const HIST: usize>(
        editor: &mut LineEditor<MAX_LINE, HIST>,
        input: &[u8],
        serial: &mut MockSerial,
    ) -> Vec<std::string::String> {
        use std::borrow::ToOwned;
        let mut submitted = Vec::new();
        for &b in input {
            if let LineEditOutcome::Submitted(len) = editor.feed_byte(b, true, serial).unwrap() {
                if let Some(s) = editor.take_submitted(len) {
                    submitted.push(s.to_owned());
                }
                editor.print_prompt(serial).unwrap();
            }
        }
        submitted
    }

    #[test]
    fn line_editor_history_up_down_wraparound_dedup_and_draft_restore() {
        // 履歴容量 3 スロットでリングバッファのラップアラウンド・連続重複除外・下書き復元を検証
        let mut editor: LineEditor<32, 3> = LineEditor::new();
        let mut serial = MockSerial { out: Vec::new() };
        editor.print_prompt(&mut serial).unwrap();

        // 4 件実行（うち status は連続重複 2 回 + 空白のみの行 1 回）-> 保持履歴は古い順で ["board", "led fast", "status"]
        let cmds = feed_all_and_collect(
            &mut editor,
            b"version\rboard\rled fast\rstatus\rstatus\r   \r",
            &mut serial,
        );
        assert_eq!(
            cmds,
            ["version", "board", "led fast", "status", "status", "   "]
        );
        assert_eq!(editor.history_len(), 3);

        // 途中まで "aux o" を入力してから ↑×4 (上限3で止まる: status -> led fast -> board) -> ↓×3 で下書き "aux o" に戻り "n\r" で確定
        serial.out.clear();
        let mut term = VirtualTermLine::new();
        editor.print_prompt(&mut serial).unwrap();
        term.feed_output(&serial.out);
        serial.out.clear();

        let step_up_3 = b"aux o\x1b[A\x1b[A\x1b[A\x1b[A";
        for &b in step_up_3 {
            editor.feed_byte(b, true, &mut serial).unwrap();
        }
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> board");
        assert_eq!(term.col, b"sunshow> board".len());

        // ↓ 1 回で "led fast" (SS3 シーケンス ESC O B も検証)
        serial.out.clear();
        for &b in b"\x1bOB" {
            editor.feed_byte(b, true, &mut serial).unwrap();
        }
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> led fast");
        assert_eq!(term.col, b"sunshow> led fast".len());

        // ↓ 2 回で元の入力途中の下書き "aux o" が完全に復元され、残りも消去されていること
        serial.out.clear();
        for &b in b"\x1b[B\x1b[B" {
            editor.feed_byte(b, true, &mut serial).unwrap();
        }
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> aux o");
        assert_eq!(term.col, b"sunshow> aux o".len());

        // 続き "n" を打って確定すると "aux on" が実行され、次に ↑ (ESC O A) で "aux on" が呼び出せること
        let res = feed_all_and_collect(&mut editor, b"n\r\x1bOA\r", &mut serial);
        assert_eq!(res, ["aux on", "aux on"]);
    }

    #[test]
    fn line_editor_cursor_left_right_insert_delete_and_async_reprint() {
        let mut editor: LineEditor<32, 4> = LineEditor::new();
        let mut serial = MockSerial { out: Vec::new() };
        let mut term = VirtualTermLine::new();

        editor.print_prompt(&mut serial).unwrap();
        // 1) "l fast" と入力 -> Home (\x1b[H) -> 右1回 (\x1b[C) -> "ed" を途中挿入 -> "led fast"
        for &b in b"l fast\x1b[H\x1b[Ced" {
            editor.feed_byte(b, true, &mut serial).unwrap();
        }
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> led fast");
        assert_eq!(editor.cursor_pos(), 3);
        assert_eq!(term.col, b"sunshow> ".len() + 3);

        // 2) 非同期ログが割り込んだ後の reprint_prompt_and_input でもカーソル位置 (3) が正確に復元されること
        serial.out.clear();
        serial.write_bytes(b"\r\n[INF] async: tick\r\n").unwrap();
        editor.reprint_prompt_and_input(&mut serial).unwrap();
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> led fast");
        assert_eq!(term.col, b"sunshow> ".len() + 3);

        // 3) End (\x1b[4~) -> 左4回 (\x1b[D × 4: 'f' の位置) -> Delete (\x1b[3~ × 4 で "fast" 削除) -> "on" 入力
        //    さらに未知の修飾キー付き CSI (\x1b[1;5C, \x1b[5~) が来てもゴミ文字が混入しないこと
        serial.out.clear();
        for &b in b"\x1b[4~\x1b[D\x1b[D\x1b[D\x1b[D\x1b[3~\x1b[3~\x1b[3~\x1b[3~\x1b[1;5C\x1b[5~oXn\x1b[D\x08" {
            editor.feed_byte(b, true, &mut serial).unwrap();
        }
        term.feed_output(&serial.out);
        assert_eq!(term.visible_trimmed(), "sunshow> led on");
        assert_eq!(editor.cursor_pos(), 5); // 'n' の手前 ("led o|n")
        assert_eq!(term.col, b"sunshow> ".len() + 5);

        // 4) カーソルが行途中 ("led o|n") にある状態でそのまま Enter を押しても行全体 ("led on") が確定すること
        let done = feed_all_and_collect(&mut editor, b"\r", &mut serial);
        assert_eq!(done, ["led on"]);

        // 5) HISTORY_DEPTH = 0 の最小構成でも左右カーソル編集が安全に動作すること
        let mut zero_hist: LineEditor<16, 0> = LineEditor::new();
        let mut zero_io = MockSerial { out: Vec::new() };
        let out = feed_all_and_collect(&mut zero_hist, b"\x1b[Apg\x1b[Din\r", &mut zero_io);
        assert_eq!(out, ["ping"]);
    }

    #[test]
    fn lightweight_number_and_log_formatting() {
        let mut serial = MockSerial { out: Vec::new() };
        write_u32_dec(&mut serial, 0).unwrap();
        serial.write_bytes(b",").unwrap();
        write_u32_dec(&mut serial, 123456).unwrap();
        serial.write_bytes(b",").unwrap();
        write_u32_hex(&mut serial, 0x0800_12AB).unwrap();
        assert_eq!(&serial.out, b"0,123456,0x080012AB");

        serial.out.clear();
        write_log(&mut serial, LogLevel::Info, "boot", "ready").unwrap();
        assert_eq!(&serial.out, b"[INF] boot: ready\r\n");
    }

    #[test]
    fn logical_watchdog_detects_hung_task() {
        let mut wdt: TaskWatchdog<4> = TaskWatchdog::new();
        let t1 = TaskId(1);
        let t2 = TaskId(2);
        wdt.register(t1, 100, 0).unwrap();
        wdt.register(t2, 100, 0).unwrap();

        wdt.feed(t1, 80).unwrap();
        assert_eq!(wdt.check_expired(90), None);
        assert_eq!(wdt.check_expired(120), Some(t2));

        struct MockHwWdt {
            feeds: u32,
        }
        impl HardwareWatchdog for MockHwWdt {
            fn feed(&mut self) {
                self.feeds += 1;
            }
            fn timeout_ms(&self) -> u32 {
                500
            }
        }

        let mut hw = MockHwWdt { feeds: 0 };
        assert_eq!(wdt.supervise_with_hw(90, &mut hw), Ok(()));
        assert_eq!(hw.feeds, 1);
        // t2 がタイムアウトした時点では物理 IWDG のフィードが即停止され Err(t2) が返る！
        assert_eq!(wdt.supervise_with_hw(120, &mut hw), Err(t2));
        assert_eq!(hw.feeds, 1);
    }

    #[test]
    fn interrupt_driven_async_uart_backpressure_and_auto_txeie_masking() {
        use core::pin::pin;
        use core::task::Poll;
        use std::collections::VecDeque;
        use sunshow_hal::{
            AsyncSerialRead, AsyncSerialWrite, NonBlockingSerialHw,
        };
        use sunshow_kernel::{AtomicWakeFlag, CriticalCell};
        use sunshow_kernel::__arch::HostArch;

        struct MockFifoUartHw {
            tx_fifo: VecDeque<u8>,
            tx_fifo_cap: usize,
            tx_wire: Vec<u8>,
            rx_fifo: VecDeque<Result<u8, HalError>>,
            rx_ie: bool,
            tx_ie: bool,
        }

        impl MockFifoUartHw {
            fn drain_one_tx_to_wire(&mut self) {
                if let Some(b) = self.tx_fifo.pop_front() {
                    self.tx_wire.push(b);
                }
            }
        }

        impl NonBlockingSerialHw for MockFifoUartHw {
            fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
                match self.rx_fifo.pop_front() {
                    Some(Ok(b)) => Ok(Some(b)),
                    Some(Err(e)) => Err(e),
                    None => Ok(None),
                }
            }
            fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
                if self.tx_fifo.len() >= self.tx_fifo_cap {
                    return Ok(false);
                }
                self.tx_fifo.push_back(byte);
                Ok(true)
            }
            fn is_tx_complete(&self) -> bool {
                self.tx_fifo.is_empty()
            }
            fn set_rx_interrupt(&mut self, enabled: bool) {
                self.rx_ie = enabled;
            }
            fn set_tx_empty_interrupt(&mut self, enabled: bool) {
                self.tx_ie = enabled;
            }
        }

        // TX チャネル容量 4B + HW TX FIFO 容量 2B の極小構成に対して 9B ("SUNSHOW!\n") をゼロスピン非同期送信！
        static PIPE: InterruptUartPipe<HostArch, 4, 8> = InterruptUartPipe::new();
        static HW_CELL: CriticalCell<HostArch, Option<MockFifoUartHw>> = CriticalCell::new(None);

        HW_CELL.with(|slot| {
            *slot = Some(MockFifoUartHw {
                tx_fifo: VecDeque::new(),
                tx_fifo_cap: 2,
                tx_wire: Vec::new(),
                rx_fifo: VecDeque::new(),
                rx_ie: false,
                tx_ie: false,
            });
        });

        let mut port = AsyncUartPort::new(&PIPE, &HW_CELL);
        port.enable_rx().unwrap();
        assert!(HW_CELL.with(|s| s.as_ref().unwrap().rx_ie));

        let tx_wake = AtomicWakeFlag::new();
        {
            let mut wr_fut = pin!(async {
                port.write_all(b"SUNSHOW!\n").await.unwrap();
                port.flush().await.unwrap();
            });

            // 初回 poll: HW FIFO (2B) + staged (1B) + TX チャネル (4B) = 7B まで詰まり、残り 2B でビジースピンせず Pending 待機！
            assert_eq!(tx_wake.poll_if_woken(wr_fut.as_mut()), Some(Poll::Pending));
            assert!(HW_CELL.with(|s| s.as_ref().unwrap().tx_ie)); // 送信残ありのため TXEIE=true

            // ISR が発火するたびに HW FIFO が排出・補充され、自動的に tx_wake が叩かれて全 9B が 1B の欠落もなく送出完了する！
            for _ in 0..12 {
                HW_CELL.with(|slot| {
                    let hw = slot.as_mut().unwrap();
                    hw.drain_one_tx_to_wire();
                    PIPE.on_interrupt(hw);
                });
                if matches!(tx_wake.poll_if_woken(wr_fut.as_mut()), Some(Poll::Ready(()))) {
                    break;
                }
            }
        }

        // 全バイト排出後は ISR が自動的に TX 空き割り込みをマスク (tx_ie == false) して割り込みストームを防止していること！
        HW_CELL.with(|slot| {
            let hw = slot.as_mut().unwrap();
            while !hw.tx_fifo.is_empty() {
                hw.drain_one_tx_to_wire();
            }
            PIPE.on_interrupt(hw);
            assert_eq!(&hw.tx_wire, b"SUNSHOW!\n");
            assert!(!hw.tx_ie);
        });

        // RX 側：Overrun エラー 1 回を挟みつつ "OK" が到着した際、エラーラッチを記録しつつ read_exact が正確に完了すること
        let rx_wake = AtomicWakeFlag::new();
        let mut rx_buf = [0u8; 2];
        {
            let mut rd_fut = pin!(port.read_exact(&mut rx_buf));
            assert_eq!(rx_wake.poll_if_woken(rd_fut.as_mut()), Some(Poll::Pending));

            HW_CELL.with(|slot| {
                let hw = slot.as_mut().unwrap();
                hw.rx_fifo.push_back(Err(HalError::Overrun));
                hw.rx_fifo.push_back(Ok(b'O'));
                hw.rx_fifo.push_back(Ok(b'K'));
                PIPE.on_interrupt(hw);
            });

            assert_eq!(
                rx_wake.poll_if_woken(rd_fut.as_mut()),
                Some(Poll::Ready(Ok(())))
            );
        }
        assert_eq!(&rx_buf, b"OK");
        assert_eq!(PIPE.rx_error_count(), 1);
    }

    #[test]
    fn shared_spi_i2c_priority_mutex_bus_and_interrupt_edge_pin() {
        use core::cell::Cell;
        use core::pin::pin;
        use core::task::Poll;
        use sunshow_hal::{
            AsyncI2cBus, AsyncSpiDevice, AsyncWaitPin, DigitalInput, DigitalOutput, I2cBus,
            SpiBus, SpiOperation,
        };
        use sunshow_kernel::{AtomicWakeFlag, PriorityMutex};
        use sunshow_kernel::__arch::HostArch;

        struct MockSpiBus {
            fail_next: bool,
            log: Vec<u8>,
        }
        impl SpiBus for MockSpiBus {
            fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), HalError> {
                if self.fail_next {
                    return Err(HalError::Timeout);
                }
                self.log.extend_from_slice(write);
                for (i, slot) in read.iter_mut().enumerate() {
                    *slot = write.get(i).copied().unwrap_or(0) ^ 0xFF;
                }
                Ok(())
            }
            fn flush(&mut self) -> Result<(), HalError> {
                Ok(())
            }
        }

        struct TrackedCs<'a>(&'a Cell<bool>);
        impl DigitalOutput for TrackedCs<'_> {
            fn set_high(&mut self) -> Result<(), HalError> {
                self.0.set(true);
                Ok(())
            }
            fn set_low(&mut self) -> Result<(), HalError> {
                self.0.set(false);
                Ok(())
            }
            fn toggle(&mut self) -> Result<(), HalError> {
                self.0.set(!self.0.get());
                Ok(())
            }
        }

        let spi_mutex: PriorityMutex<HostArch, MockSpiBus> = PriorityMutex::new(MockSpiBus {
            fail_next: false,
            log: Vec::new(),
        });
        let cs1_high = Cell::new(true);
        let mut dev1 = SharedSpiDevice::new(&spi_mutex, TrackedCs(&cs1_high));

        let wake = AtomicWakeFlag::new();
        let mut rx = [0u8; 2];
        {
            let mut ops = [
                SpiOperation::Write(&[0x9F]),
                SpiOperation::Transfer(&mut rx, &[0x11, 0x22]),
            ];
            let mut fut = pin!(AsyncSpiDevice::transaction(&mut dev1, &mut ops));
            assert_eq!(wake.poll_if_woken(fut.as_mut()), Some(Poll::Ready(Ok(()))));
        }
        assert_eq!(rx, [0xEE, 0xDD]);
        assert!(cs1_high.get()); // 完了後に CS が High に戻っていること

        // 転送途中でエラーが発生しても、CS が Low のまま放置されず必ず High (非選択) に復帰すること！
        spi_mutex.try_lock().unwrap().fail_next = true;
        wake.wake();
        {
            let mut fut = pin!(AsyncSpiDevice::write(&mut dev1, &[0xAA]));
            assert_eq!(
                wake.poll_if_woken(fut.as_mut()),
                Some(Poll::Ready(Err(HalError::Timeout)))
            );
        }
        assert!(cs1_high.get());

        // SharedI2cBus の複製配布と非同期 write_read 検証
        struct MockI2c;
        impl I2cBus for MockI2c {
            fn write(&mut self, _addr: u8, _bytes: &[u8]) -> Result<(), HalError> {
                Ok(())
            }
            fn read(&mut self, _addr: u8, buf: &mut [u8]) -> Result<(), HalError> {
                buf.fill(0x42);
                Ok(())
            }
            fn write_read(&mut self, addr: u8, _wr: &[u8], rd: &mut [u8]) -> Result<(), HalError> {
                if addr == 0x48 {
                    rd.copy_from_slice(&[0x19, 0x80]);
                    Ok(())
                } else {
                    Err(HalError::Nack)
                }
            }
        }
        let i2c_mutex: PriorityMutex<HostArch, MockI2c> = PriorityMutex::new(MockI2c);
        let mut sensor_a = SharedI2cBus::new(&i2c_mutex);
        let mut sensor_b = sensor_a; // Copy で別ドライバへ共有可能
        let mut temp_raw = [0u8; 2];
        wake.wake();
        {
            let mut f_a = pin!(AsyncI2cBus::write_read(
                &mut sensor_a,
                0x48,
                &[0x00],
                &mut temp_raw
            ));
            assert_eq!(wake.poll_if_woken(f_a.as_mut()), Some(Poll::Ready(Ok(()))));
        }
        assert_eq!(temp_raw, [0x19, 0x80]);
        assert_eq!(I2cBus::write_read(&mut sensor_b, 0x77, &[0x00], &mut temp_raw), Err(HalError::Nack));

        // InterruptEdgePin (EXTI 非同期エッジ待機) 検証
        struct MockInPin(bool);
        impl DigitalInput for MockInPin {
            fn is_high(&self) -> Result<bool, HalError> {
                Ok(self.0)
            }
        }
        static EDGE_NOTIFIER: InterruptEdgeNotifier<HostArch> = InterruptEdgeNotifier::new();
        let mut edge_pin = InterruptEdgePin::new(MockInPin(true), &EDGE_NOTIFIER);
        let edge_wake = AtomicWakeFlag::new();
        {
            let mut wait_fall = pin!(edge_pin.wait_for_falling_edge());
            assert_eq!(edge_wake.poll_if_woken(wait_fall.as_mut()), Some(Poll::Pending));
            // 立ち上がりエッジでは起床してもまだ完了しない
            EDGE_NOTIFIER.notify_edge_in_isr(true, false);
            assert_eq!(edge_wake.poll_if_woken(wait_fall.as_mut()), Some(Poll::Pending));
            // 立ち下がりエッジ ISR で即座に完了する！
            EDGE_NOTIFIER.notify_edge_in_isr(false, true);
            assert_eq!(
                edge_wake.poll_if_woken(wait_fall.as_mut()),
                Some(Poll::Ready(Ok(())))
            );
        }
    }
}
